#!/usr/bin/env python3
"""ROS Jazzy Fake 검증. 로컬 컨트롤과 이 스크립트가 띄운 실행기만 사용한다."""
import argparse
import csv
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from repair_interfaces.action import MoveTo, PickPlace
from repair_interfaces.msg import ItemRequest, TaskState
from repair_interfaces.srv import Detect, InventoryAdjust, Summon, TaskCancel, WorkDone, WorkRequest
from std_srvs.srv import SetBool

from repair_common import names
from repair_control.control_node import ControlNode


def wait_for(check, label, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if value := check():
            return value
        time.sleep(0.02)
    raise AssertionError(f'timeout: {label}')


class Probe:
    def __init__(self, control, node):
        self.control = control
        self.node = node
        self.moves = []
        self.servers = []
        self.clients = {}
        self.params = AsyncParameterClient(node, '/fake_cooperative_executor')

    def provide_robot(self, rid):
        def move(handle):
            self.moves.append(rid)
            handle.succeed()
            return MoveTo.Result(success=True)

        def pick_place(handle):
            handle.succeed()
            return PickPlace.Result(success=True)

        self.servers.extend([
            ActionServer(self.node, MoveTo, names.ns(rid, names.MOVE_TO), move),
            ActionServer(self.node, PickPlace, names.ns(rid, names.PICK_PLACE), pick_place),
        ])
        wait_for(self.control.robots[rid].online, f'{rid} ready')

    def call(self, kind, name, **fields):
        if name not in self.clients:
            self.clients[name] = self.node.create_client(kind, name)
        client = self.clients[name]
        assert client.wait_for_service(timeout_sec=10), name
        future = client.call_async(kind.Request(**fields))
        wait_for(future.done, name)
        return future.result()

    def request(self, *items, workplace='lift_1', robot_ids=()):
        return self.call(WorkRequest, names.WORK_REQUEST, workplace=workplace,
                         items=[ItemRequest(item=item, count=1) for item in items], robot_ids=list(robot_ids))

    def configure(self, **values):
        future = self.params.set_parameters([Parameter(name, value=value) for name, value in values.items()])
        wait_for(future.done, 'set Fake parameters')
        assert all(r.successful for r in future.result().results), future.result()

    def count(self):
        return self.control.inventory.items[names.FRONT_BUMPER]['count']

    def restock(self):
        response = self.call(InventoryAdjust, names.INVENTORY_ADJUST, item=names.FRONT_BUMPER, delta=1)
        assert response.accepted and response.count == 1, response

    def start(self):
        resp = self.request(names.FRONT_BUMPER, robot_ids=('robot2', 'robot1'))
        assert resp.accepted, resp.message
        task = self.control.tasks.get(resp.task_id)
        assert task.robot_ids == ['robot2', 'robot1']
        assert self.count() == 0
        self.assert_held(task)
        return task

    def assert_held(self, task):
        node = self.control
        assert not task.finished()
        assert all(r.task_id == task.id and not r.available() for r in node.robots.values())
        snap = node.reservations.snapshot()
        assert snap['stock'] == snap['lift_1_tray'] == task.id
        assert node.reservations.zone_snapshot()['lane_lift_1'] == task.id
        assert not node.reservations.try_acquire('lift_1_park_1', 'other_robot')
        assert not node.reservations.lock_zones(['lane_lift_1'], 'lift', node.robots.values())[0]
        assert self.moves == []

    def assert_released(self, task, state):
        wait_for(task.finished, 'terminal task')
        assert task.state == state, (task.state, task.step)
        node = self.control
        assert all(r.task_id == '' and r.available() for r in node.robots.values())
        assert task.id not in node.reservations.snapshot().values()
        assert node.reservations.zone_snapshot() == {}
        rows = node.db.tasks()
        expected = {TaskState.SUCCESS: 'SUCCESS', TaskState.FAILED: 'FAILED', TaskState.CANCELED: 'CANCELED'}
        assert (rows[0]['task_id'], rows[0]['state']) == (task.id, expected[state]), rows[0]
        assert self.moves == []

    def test_admission(self):
        self.provide_robot('robot1')
        initial = self.control.reservations.snapshot()
        assert not self.request(names.FRONT_BUMPER).accepted
        assert not self.request(names.FRONT_BUMPER, names.DRIVER).accepted
        assert not self.request(names.FRONT_BUMPER, names.FRONT_BUMPER).accepted
        self.provide_robot('robot2')
        assert not self.request(names.FRONT_BUMPER, robot_ids=('robot1', 'robot1')).accepted
        assert not self.control.tasks.tasks and not self.control.db.tasks()
        assert self.control.reservations.snapshot() == initial
        assert not self.control.reservations.zone_snapshot()
        assert self.count() == 1 and all(not r.task_id for r in self.control.robots.values())

    def test_success(self):
        self.configure(phase_sec=0.5)
        task = self.start()
        assert not self.request(names.FRONT_BUMPER).accepted
        assert not self.request(names.FRONT_BUMPER, workplace='lift_2').accepted
        assert not self.request(names.DRIVER, workplace='lift_2', robot_ids=('robot1',)).accepted
        assert len(self.control.db.tasks()) == 1
        for phase in ('집결', '협동 운반', '안착 확인', '양쪽 퇴각', '두 대 복귀'):
            wait_for(lambda: task.step == phase, phase)
            self.assert_held(task)
        self.assert_released(task, TaskState.SUCCESS)
        assert self.count() == 0

    def test_failure(self):
        self.restock()
        self.configure(fail_robot='robot1', follower_stop_sec=0.5)
        task = self.start()
        wait_for(lambda: 'Leader=True Follower=False' in task.step, 'only leader stopped')
        self.assert_held(task)
        self.assert_released(task, TaskState.FAILED)
        assert self.count() == 0  # 운반에 진입한 뒤에는 픽업 지점 재고를 복원하지 않는다.

    def cancel(self, task):
        response = self.call(TaskCancel, names.TASK_CANCEL, task_id=task.id)
        assert response.accepted, response.message

    def test_cancel_with_delayed_stop(self):
        self.restock()
        self.configure(fail_robot='', follower_stop_sec=1.5)
        task = self.start()
        wait_for(lambda: task.step == '협동 운반', 'transport')
        self.cancel(task)
        wait_for(lambda: 'Leader=True Follower=False' in task.step, 'only leader stopped')
        self.assert_held(task)
        wait_for(lambda: '응답 시간 초과' in task.step, 'stop timeout')
        self.assert_held(task)
        response = self.call(Summon, names.SUMMON, robot_id='robot1', location='charge_A')
        assert not response.accepted
        assert not self.request(names.DRIVER, workplace='lift_2', robot_ids=('robot2',)).accepted
        self.assert_released(task, TaskState.CANCELED)
        assert self.count() == 0

        self.restock()
        self.configure(phase_sec=1.0, follower_stop_sec=0.0)
        reassigned = self.start()
        wait_for(lambda: reassigned.step == '집결', 'gather')
        self.cancel(reassigned)
        self.assert_released(reassigned, TaskState.CANCELED)
        assert self.count() == 1  # 픽업 전 취소는 DB 종료와 함께 재고를 복원한다.

    def test_estop(self):
        self.configure(phase_sec=0.5, follower_stop_sec=0.8)
        task = self.start()
        wait_for(lambda: task.step == '협동 운반', 'transport')
        assert self.call(SetBool, names.ESTOP, data=True).success
        assert self.call(SetBool, names.ESTOP, data=False).success
        wait_for(lambda: 'Leader=True Follower=False' in task.step, 'stop survives immediate estop clear')
        self.assert_held(task)
        self.assert_released(task, TaskState.CANCELED)

    def test_single_tool(self):
        def detect(_request, response):
            response.success = True
            response.pose.pose.orientation.w = 1.0
            return response

        self.node.create_service(Detect, names.DETECT, detect)
        response = self.request(names.DRIVER, robot_ids=('robot1',))
        assert response.accepted, response.message
        task = self.control.tasks.get(response.task_id)
        assert task.robot_ids == ['robot1']
        wait_for(lambda: task.state == TaskState.ASSISTING, 'single tool delivered')
        assert self.call(WorkDone, names.WORK_DONE, task_id=task.id).accepted
        wait_for(task.finished, 'single tool returned')
        assert task.state == TaskState.SUCCESS, task.step
        assert self.moves and set(self.moves) == {'robot1'}
        self.moves.clear()
        self.assert_released(task, TaskState.SUCCESS)
        assert self.control.inventory.items[names.DRIVER]['count'] == 2

    def test_legacy_report_without_stop(self):
        self.provide_robot('robot1')
        self.provide_robot('robot2')
        self.configure(phase_sec=0.15, legacy_isaac_report=True)
        task = self.start()
        wait_for(lambda: '종료 결과에서 양쪽 정지 미확인' in task.step, 'terminal result without stop')
        self.assert_held(task)
        self.cancel(task)
        assert not self.request(names.DRIVER, workplace='lift_2', robot_ids=('robot1',)).accepted
        assert not self.call(Summon, names.SUMMON, robot_id='robot2', location='charge_B').accepted
        self.assert_held(task)
        assert self.control.db.unfinished_for_item(names.FRONT_BUMPER) == [task.id]
        assert self.count() == 0

    def test_disconnect(self, executor_process):
        self.restock()
        task = self.start()
        wait_for(lambda: task.step == '협동 운반', 'transport')
        executor_process.kill()
        executor_process.wait(timeout=5)
        self.assert_held(task)
        # DDS discovery can outlive a killed process. Allow the lease or the
        # execution deadline and stop grace period to expire.
        wait_for(lambda: '실행기 연결 단절' in task.step or '응답 시간 초과' in task.step,
                 'executor loss', timeout=40)
        self.assert_held(task)
        assert self.control.db.unfinished_for_item(names.FRONT_BUMPER) == [task.id]
        assert self.count() == 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--missing-stop-only', action='store_true',
                        help='Run the terminal legacy report case in a fresh control process.')
    args = parser.parse_args()
    run_dir = Path(os.environ['EXPERIMENT_RUN_DIR'])
    rclpy.init(args=['--ros-args', '-p', f'db_path:={run_dir / "coop.db"}',
                     '-p', 'robots:=robot1,robot2', '-p', 'cooperative_transport:=true',
                     '-p', 'cooperative_stop_timeout:=0.7', '-p', 'cooperative_timeout:=30.0'])
    control = ControlNode()
    node = Node('cooperative_probe', use_global_arguments=False)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(control)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    probe = Probe(control, node)
    fake = subprocess.Popen([sys.executable, '-c',
                             'from repair_control.fake_cooperative_executor import main; main()'])
    try:
        wait_for(control.cooperative_client.server_is_ready, 'cooperative executor ready')
        with (run_dir / 'measurements.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['series', 'wall_s', 'passed'])
            checks = (probe.test_legacy_report_without_stop,) if args.missing_stop_only else (
                probe.test_admission, probe.test_success, probe.test_failure,
                probe.test_cancel_with_delayed_stop, probe.test_estop, probe.test_single_tool, probe.test_disconnect)
            for check in checks:
                started = time.monotonic()
                passed = False
                try:
                    check(fake) if check == probe.test_disconnect else check()
                    passed = True
                    print(f'{check.__name__}: PASS', flush=True)
                finally:
                    writer.writerow([check.__name__, f'{time.monotonic() - started:.3f}', int(passed)])
    finally:
        if fake.poll() is None:
            fake.terminate()
            try:
                fake.wait(timeout=5)
            except subprocess.TimeoutExpired:
                fake.kill()
                fake.wait()
        executor.shutdown()
        spin.join(timeout=5)
        rclpy.try_shutdown()
        control.db.close()
        control.destroy_node()
        node.destroy_node()


if __name__ == '__main__':
    main()
