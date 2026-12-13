#!/usr/bin/env python3
"""Real RMF dispatcher and EasyFullControl, with no navigation or robot clients."""
import asyncio
from datetime import timedelta
import json
from pathlib import Path
from queue import SimpleQueue
import threading
import time

import numpy as np
import rclpy
import rmf_adapter
from rmf_adapter import easy_full_control as efc
from rmf_adapter.fleet_update_handle import Confirmation
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from websockets import serve

from repair_common.config_loader import load_equipment, load_locations
from repair_control.events import EventLog
from repair_control.fake_equipment_executor import CATEGORY, FakeEquipmentExecutor
from repair_control.reservations import Reservations
from repair_control.rmf_backend import RmfIo
from repair_control.task_manager import TaskManager
from repair_database.db import RepairDB

CONFIG = Path(__file__).resolve().parent
SCENARIOS = [
    ('complete', 'success', .30, 'COMPLETE', 'completed', 1, False),
    ('failure', 'failure', .30, 'FAILED', 'canceled', 1, False),
    ('delayed', 'success', .65, 'COMPLETE', 'completed', 1, False),
    ('offline', 'offline', 0, 'OFFLINE', 'canceled', 0, False),
    ('missing', 'missing', 0, 'TIMEOUT', 'canceled', 1, True),
    ('redelivery', 'success', .30, 'COMPLETE', 'completed', 1, False),
    ('cancel', 'success', .65, 'CANCELED', 'canceled', 1, False),
    ('identity_robot1', 'success', .30, 'COMPLETE', 'completed', 1, False),
    ('identity_robot2', 'success', .30, 'COMPLETE', 'completed', 1, False),
    ('duplicate_completion', 'success', .30, 'COMPLETE', 'completed', 1, False),
]


async def websocket(updates, port, stop):
    async def receive(socket):
        async for raw in socket:
            message = json.loads(raw)
            if message.get('type') == 'task_state_update':
                updates.put(message['data'])

    async with serve(receive, '127.0.0.1', 0) as server:
        port.put(server.sockets[0].getsockname()[1])
        await asyncio.to_thread(stop.wait)


def main():
    rclpy.init()
    rmf_adapter.init_rclcpp()
    node = rclpy.create_node('d10_fake_control')
    node.cb = rclpy.callback_groups.ReentrantCallbackGroup()
    node.estop = False
    node.robots = {}
    node.reservations = Reservations(load_locations().get('zones'))
    io = RmfIo(node)
    relay = node.create_publisher(String, '/repair_rmf/task_states',
                                  QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    updates, port, actions = SimpleQueue(), SimpleQueue(), SimpleQueue()
    stop = threading.Event()
    server = threading.Thread(target=lambda: asyncio.run(websocket(updates, port, stop)), daemon=True)
    server.start()
    adapter = None
    try:
        ws_port = port.get(timeout=5)
        adapter = rmf_adapter.Adapter.make('d10_fake', wait_time=timedelta(seconds=15))
        assert adapter is not None, 'RMF schedule unavailable'
        adapter.start()
        config = efc.FleetConfiguration.from_config_files(
            str(CONFIG / 'fleet.yaml'), str(CONFIG / 'graph.yaml'), f'ws://127.0.0.1:{ws_port}')
        fleet = adapter.add_easy_fleet(config)

        def consider(_):
            confirmation = Confirmation()
            confirmation.accept()
            return confirmation

        fleet.more().consider_composed_requests(consider)
        fleet.more().add_performable_action(CATEGORY, consider)
        robots = {}

        def unexpected_move(*_):
            actions.put((None, None, None, None))

        for robot, x in [('robot1', 0.), ('robot2', 9.)]:
            state = efc.RobotState('L1', np.array([x, 0., 0.]), 1.)
            callbacks = efc.RobotCallbacks(
                unexpected_move, lambda _: None,
                lambda cat, desc, exe, rid=robot: actions.put((rid, cat, desc, exe)))
            handle = fleet.add_robot(robot, state, config.get_known_robot_configuration(robot), callbacks)
            assert handle is not None
            robots[robot] = (handle, state, callbacks)

        def spin():
            rclpy.spin_once(node, timeout_sec=.02)
            while not updates.empty():
                relay.publish(String(data=json.dumps(updates.get_nowait())))
            for handle, state, _ in robots.values():
                handle.update(state, None)

        deadline = time.monotonic() + 12
        while not io.ready() or any(handle.more() is None for handle, _, _ in robots.values()):
            assert time.monotonic() < deadline, 'RMF fleet/API not ready'
            spin()

        for scenario in SCENARIOS:
            verify(node, io, robots, actions, spin, scenario)
    finally:
        if adapter is not None:
            adapter.stop()
        stop.set()
        server.join(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


def verify(node, io, robots, actions, spin, scenario):
    name, fault, delay, expected, rmf_status, starts, locked = scenario
    node.db = RepairDB(f'{name}.db')
    node.events = EventLog(node.get_logger(), node.db)
    node.tasks = TaskManager(load_locations())
    node.reservations = Reservations(load_locations().get('zones'))
    # RmfIo was created once. Keep its snapshot source aligned with the fixture.
    io._reservations = node.reservations
    identity_robot = name.removeprefix('identity_') if name.startswith('identity_') else None
    for rid, (handle, _, _) in robots.items():
        more = handle.more()
        commission = more.commission()
        commission.accept_dispatched_tasks = identity_robot in (None, rid)
        more.set_commission(commission)
    executor = FakeEquipmentExecutor(node, io, load_equipment(), fleet='l3_fake',
                                     authorized_robots=robots, outcome=fault,
                                     delay=delay, timeout=1.0, rmf_timeout=12.)
    t0 = time.monotonic()
    task = executor.submit(node.tasks.default_workplace, 'forklift', 'home')
    in_progress, delivered = None, None
    pending = []
    rejected_robot = None
    try:
        while not task.finished():
            assert time.monotonic() - t0 < 16, (name, task.step)
            spin()
            executor.tick()
            while not actions.empty():
                pending.append(actions.get_nowait())
            if executor.booking and pending:
                rid, category, description, execution = pending[0]
                assert rid in robots, 'unexpected navigation'
                booking = robots[rid][0].more().current_task_id()
                # An action callback can arrive before its separate state feed.
                if io.booking_state(executor.booking) is None or io.status(executor.booking) != 'underway':
                    continue
                pending.pop(0)
                if identity_robot is not None:
                    assert rid == identity_robot
                    rejected_robot = next(robot for robot in robots if robot != rid)
                    assert not executor.deliver(booking, category, description, execution, robot_id=rejected_robot)
                    assert not task.robot_ids and executor.execution is None
                    assert not node.db.equipment_locks() and not node.db._all('SELECT * FROM equipment_log')
                    assert not node.db._all("SELECT * FROM tasks WHERE state = 'SUCCESS'")
                assert executor.deliver(booking, category, description, execution, robot_id=rid), (
                    name, booking, executor.booking, io.booking_state(executor.booking))
                delivered = (booking, category, description, execution)
                if name == 'redelivery':
                    assert not executor.deliver(*delivered, robot_id=rid)
            if task.step == 'IN_PROGRESS' and in_progress is None:
                in_progress = time.monotonic() - t0
                assert node.db.equipment_locks()
                if name == 'cancel':
                    task.cancel_event.set()
        if name == 'duplicate_completion':
            # Replay a completion and a full callback after the terminal state.
            executor.results.put((True, 'COMPLETE'))
            assert not executor.deliver(*delivered, robot_id=rid)
            executor.tick()
        assert task.step == expected, (name, task.step, node.db.tasks())
        assert io.status(executor.booking) == rmf_status, (name, io.status(executor.booking))
        assert executor.clients['forklift'].starts == starts
        assert bool(node.db.equipment_locks()) == locked
        assert bool(node.reservations.zone_snapshot()) == locked
        assert (in_progress is not None) == bool(starts)
        assert len(node.db._all('SELECT * FROM equipment_log')) == starts
        assert node.db.tasks()[0]['finished_at'] is not None
        assert node.db.tasks()[0]['robots'] == rid
        assert not node.db.write_errors
        record = dict(scenario=name, outcome=task.step, rmf_status=rmf_status, starts=starts,
                      reservation_retained=locked, in_progress_wall_s=in_progress,
                      terminal_wall_s=time.monotonic() - t0, booking=executor.booking, robot=rid, rejected_robot=rejected_robot)
        print(json.dumps(record), flush=True)
        with open('measurements.jsonl', 'a') as output:
            output.write(json.dumps(record) + '\n')
    finally:
        node.db.close()


if __name__ == '__main__':
    main()
