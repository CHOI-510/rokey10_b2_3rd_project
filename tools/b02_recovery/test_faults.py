"""Production callbacks, GUI ROS node and SQLite with Fake device endpoints."""
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import closing
from threading import Event, Lock, Thread
from types import SimpleNamespace

import pytest
import rclpy
from PyQt5.QtWidgets import QApplication
from rclpy.executors import MultiThreadedExecutor
from repair_control import clients, control_node
from repair_control.equipment import EquipmentClient
from repair_control.scenario_fsm import ScenarioRunner
from repair_database.db import RepairDB
from repair_gui.worker_gui import GuiNode, MainWindow, PendingWork
from repair_interfaces.msg import ItemRequest, RobotState, TaskState
from repair_interfaces.srv import IdempotentWorkRequest, WorkRequest
from test_equipment import FakeClient
from test_equipment_locks import control as equipment_control
from test_robot_client import AC
from test_work_admission import AdmissionNode, starts  # noqa: F401

from fakes import FakeNode, wait_until


def request(**kwargs):
    return WorkRequest.Request(items=[ItemRequest(item='part_A', count=1)], **kwargs)


class RosSession:
    def __init__(self, db_path):
        self.db_path = db_path
        self.nodes = []
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.thread = Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def add(self, node):
        self.nodes.append(node)
        self.executor.add_node(node)
        return node

    def core(self):
        return self.add(control_node.ControlNode())

    def remove(self, node):
        self.executor.remove_node(node)
        node.destroy_node()
        self.nodes.remove(node)

    def close(self):
        assert self.executor.shutdown(timeout_sec=5)
        self.thread.join(5)
        assert not self.thread.is_alive()
        for node in list(self.nodes):
            self.remove(node)


@pytest.fixture
def ros(tmp_path, monkeypatch):
    path = tmp_path / 'core.db'
    monkeypatch.setattr(control_node, 'default_path', lambda: str(path))
    monkeypatch.setattr(clients, 'ActionClient', AC)
    monkeypatch.setattr(control_node, 'EquipmentClient', lambda *args: FakeClient())
    rclpy.init()
    session = RosSession(path)
    try:
        yield session
    finally:
        databases = [node.db for node in session.nodes if isinstance(node, control_node.ControlNode)]
        session.close()
        for db in databases:
            db.close()
        rclpy.shutdown()


@pytest.fixture(scope='module')
def qt():
    return QApplication.instance() or QApplication([])


def test_gui_reconnect(ros, monkeypatch, qt):
    # Hold the task at admission while closing/recreating the subscriber.
    monkeypatch.setattr(control_node.ScenarioRunner, 'start', lambda runner: None)
    core = ros.core()
    gui = ros.add(GuiNode())
    assert gui.cli['work'].wait_for_service(timeout_sec=5)
    window = MainWindow(gui)
    window.show()
    gui.call('work', request())
    assert wait_until(lambda: gui.status and len(gui.status.tasks) == 1)
    task, = gui.status.tasks
    window.refresh()
    assert window.task_table.item(0, 0).text() == task.task_id
    assert window.close()
    ros.remove(gui)
    task_id = task.task_id
    stored = core.tasks.get(task_id)
    ScenarioRunner(core, stored, [])._finish(TaskState.CANCELED, 'terminal while GUI disconnected')
    gui = ros.add(GuiNode())
    assert wait_until(lambda: gui.status and gui.status.tasks[0].state == TaskState.CANCELED)
    assert gui.status.tasks[0].task_id == task_id
    assert core.db.tasks()[0]['state'] == 'CANCELED'
    count = core.inventory.items['part_A']['count']
    inventory = next(row for row in gui.status.inventory if row.item == 'part_A')
    assert inventory.count == count
    assert len(core.db.tasks()) == 1
    window = MainWindow(gui)
    window.show()
    window.refresh()
    assert window.task_table.item(0, 0).text() == task_id
    assert window.task_table.item(0, 4).text() == '취소'
    assert window.close()


def test_core_restart_gui_history(ros, monkeypatch, qt):
    monkeypatch.setattr(control_node.ScenarioRunner, 'start', lambda runner: None)
    original = ros.core()
    reply = original.on_work_request(request(), WorkRequest.Response())
    assert reply.accepted
    count = original.inventory.items['part_A']['count']
    # Quiesce all callbacks before closing the old DB connection.
    ros.close()
    original.db.close()
    restarted = RosSession(ros.db_path)
    core = None
    try:
        core = restarted.core()
        gui = restarted.add(GuiNode())
        assert wait_until(lambda: gui.status is not None)
        row, = core.db.tasks()
        assert row['task_id'] == reply.task_id and row['state'] == 'CANCELED'
        inventory = next(row for row in gui.status.inventory if row.item == 'part_A')
        assert inventory.count == count == core.inventory.items['part_A']['count']
        status = {task.task_id: task.state for task in gui.status.tasks}
        window = MainWindow(gui)
        window.refresh()
        rendered_rows = window.task_table.rowCount()
        window.close()
        assert status.get(reply.task_id) == TaskState.CANCELED, (row['state'], status, rendered_rows)
    finally:
        restarted.close()
        if core is not None:
            core.db.close()


def test_gui_retry_after_delayed_reply(tmp_path, starts):
    with closing(RepairDB(str(tmp_path / 'retry.db'))) as db:
        core = AdmissionNode(db=db)
        # Withhold the first reply, then let its task finish before resending.
        # GuiNode.call is the real client path. Transport here is a held Future.
        class DelayedService:
            def service_is_ready(self):
                return True

            def call_async(self, req):
                pending = Future()
                replies.append((pending, core.on_idempotent_work_request(req, IdempotentWorkRequest.Response())))
                return pending

        replies = []
        gui = SimpleNamespace(cli={'work': DelayedService()}, messages=deque(), popups=deque())
        settings_path = tmp_path / 'gui-pending.db'
        gui.pending_work = PendingWork(settings_path)
        gui._on_reply = lambda key, res: GuiNode._on_reply(gui, key, res)
        before = core.inventory.items['part_A']['count']
        req = request()
        GuiNode.call(gui, 'work', req)
        GuiNode.call(gui, 'work', req)
        assert not gui.messages and len(starts) == 1
        assert replies[1][1] == replies[0][1]
        # An independent request for the same busy bay is still rejected.
        assert not core.on_work_request(req, WorkRequest.Response()).accepted
        first = core.tasks.get(starts[0])
        robot = core.robots[first.robot_ids[0]]
        robot.task_id = ''
        ScenarioRunner(core, first, [robot])._finish(TaskState.SUCCESS, 'Fake completed')
        gui.pending_work = PendingWork(settings_path)
        GuiNode.call(gui, 'work', req)
        for pending, reply in reversed(replies):
            pending.set_result(reply)
        assert len(starts) == len(db.tasks()) == 1, (starts, core.inventory.items['part_A']['count'], before)
        assert replies[2][1].task_id == first.id
        GuiNode.call(gui, 'work', req)
        assert replies[3][1].accepted and replies[3][1].task_id != first.id
        replies[3][0].set_result(replies[3][1])


def action_result(success, message=''):
    return SimpleNamespace(result=SimpleNamespace(success=success, message=message))


def install_action(client):
    sent, canceled = [], Event()
    result = Future()

    def send(goal, **kwargs):
        sent.append(goal)
        accepted = Future()
        accepted.set_result(SimpleNamespace(
            accepted=True, cancel_goal_async=canceled.set, get_result_async=lambda: result))
        return accepted

    client.send_goal_async = send
    return sent, canceled, result


@pytest.mark.parametrize('offline', [False, True], ids=['late-reply', 'disconnected'])
def test_vision_fault_releases_workplace(tmp_path, offline):
    # Exercise the real Vision wrapper and FSM with a lost/late response.
    with closing(RepairDB(str(tmp_path / 'vision.db'))) as db:
        node = AdmissionNode(db=db)
        detector = clients.DetectClient.__new__(clients.DetectClient)
        detector.node = node
        replies = []
        seen = []

        def call(req):
            seen.append(req.robot_id)
            future = Future()
            replies.append(future)
            return future

        waits = []
        detector.cli = SimpleNamespace(
            wait_for_service=lambda **kw: (waits.append(kw) or not offline), call_async=call)
        node.detector = SimpleNamespace(detect=lambda rid, item: detector.detect(rid, item, .025))
        before = node.inventory.items['part_A']['count']
        reply = node.on_work_request(request(robot_ids=['robot1']), WorkRequest.Response())
        assert reply.accepted
        first = node.tasks.get(reply.task_id)
        assert wait_until(first.finished)
        assert len(waits) == 3 and len(seen) == (0 if offline else 3)
        assert db.tasks()[0]['state'] == 'FAILED'
        for future in replies:
            future.set_result(SimpleNamespace(success=True, pose='stale'))
        r1 = node.robots['robot1']
        assert all(entry[0] != 'pick' for entry in r1.log)
        assert r1.state == RobotState.FAILED and not r1.task_id
        assert node.inventory.items['part_A']['count'] == before
        assert not node.tasks.active_in(first.workplace)
        assert node.reservations.snapshot()['stock'] == r1.id
        # Recover service; another robot can complete a disconnected route via the Fake FSM.
        node.detector = SimpleNamespace(detect=lambda rid, item: 'new')
        other = node.on_work_request(
            WorkRequest.Request(items=[ItemRequest(item='driver', count=1)],
                                workplace='lift_2', robot_ids=['robot2']),
            WorkRequest.Response())
        assert other.accepted
        task = node.tasks.get(other.task_id)
        try:
            assert wait_until(lambda: task.state == TaskState.ASSISTING)
            task.done_event.set()
            assert wait_until(task.finished)
            assert task.state == TaskState.SUCCESS
        finally:
            task.cancel_event.set()
            assert wait_until(task.finished)


def arm_robot(monkeypatch, node):
    monkeypatch.setattr(clients, 'ActionClient', AC)
    from repair_common.config_loader import load_robots
    return clients.RobotHandle(node, 'robot1', load_robots()['robots']['robot1'], node.locs, None)


@pytest.mark.parametrize('message', ['stop_home_failed', 'no_reply'])
def test_arm_uncertain_outcome_blocks_retry(tmp_path, monkeypatch, message):
    with closing(RepairDB(str(tmp_path / 'arm.db'))) as db:
        node = FakeNode(db=db)
        arm = arm_robot(monkeypatch, node)
        sent, canceled, result = install_action(arm._pp)
        if message != 'no_reply':
            result.set_result(action_result(False, message))
        task = node.tasks.create(['part_A'], 'lift_1', [arm])
        original_pick = arm.pick
        arm.pick = lambda item, pose: original_pick(item, pose, timeout=.025)
        from geometry_msgs.msg import PoseStamped
        node.detector.detect = lambda rid, item: PoseStamped()
        assert not ScenarioRunner(node, task, [arm])._detect_pick(arm, 'part_A')
        assert not arm.arm_safe and not arm.move_to(arm.home)
        if message == 'no_reply':
            assert canceled.is_set()
            result.set_result(action_result(True, 'late success'))
            assert not arm.arm_safe
        assert len(sent) == 1, (len(sent), arm.arm_safe, canceled.is_set())


def test_arm_success_after_active_cancel(monkeypatch):
    node = FakeNode()
    arm = arm_robot(monkeypatch, node)
    sent, canceled, result = install_action(arm._pp)
    cancel = Event()
    arm.guard = cancel.is_set
    with ThreadPoolExecutor(max_workers=1) as pool:
        running = pool.submit(arm._arm, object(), 2)
        assert wait_until(lambda: arm._goal is not None)
        cancel.set()
        arm.cancel()
        assert canceled.is_set()
        result.set_result(action_result(True, 'late success'))
        assert running.result(timeout=3) is False, (len(sent), arm.last_message, arm.arm_safe)


def test_lift_missing_result_and_restart(tmp_path):
    db_path = tmp_path / 'lift.db'
    endpoint = EquipmentClient.__new__(EquipmentClient)
    endpoint._lock = Lock()
    endpoint._goal = None
    endpoint._Goal = SimpleNamespace
    endpoint.timeout, endpoint.accept_timeout = .25, .1
    endpoint.client = SimpleNamespace(server_is_ready=lambda: True)
    sent, canceled, result = install_action(endpoint.client)
    node, manager = equipment_control(db_path, lift_1=endpoint)
    with closing(node.db):
        assert manager.command('lift_1', 'confirm_stopped_lowered')[0]
        assert manager.command('lift_1', 'raise')[0]
        assert wait_until(lambda: bool(sent))
        assert not manager.command('lift_1', 'lower')[0]
        assert not manager.command('car_1', 'exit', 'parking_2')[0]
        assert wait_until(lambda: not manager.items['lift_1'].busy())
        assert canceled.is_set() and manager.items['lift_1'].position == 'unknown'
        assert not manager.command('car_1', 'exit', 'parking_2')[0]
        result.set_result(action_result(True, 'late success'))
        assert manager.items['lift_1'].position == 'unknown'
        assert not node.db.equipment_locks()
    restarted, recovered = equipment_control(db_path)
    with closing(restarted.db):
        allowed, reason = recovered.command('car_1', 'exit', 'parking_2')
        if allowed:
            assert wait_until(lambda: not recovered.items['car_1'].busy())
        assert not allowed, (recovered.items['lift_1'].position, reason)


def test_offline_robot_does_not_block_other_admission(tmp_path, monkeypatch, starts):
    with closing(RepairDB(str(tmp_path / 'offline.db'))) as db:
        core = AdmissionNode(db=db)
        core.robots['robot1'] = arm_robot(monkeypatch, core)
        robot = core.robots['robot1']
        robot._pp.ready = False
        assert robot.to_msg().state == RobotState.OFFLINE
        reply = core.on_work_request(request(robot_ids=['robot1']), WorkRequest.Response())
        assert not reply.accepted and not db.tasks()
        reply = core.on_work_request(request(robot_ids=['robot2']), WorkRequest.Response())
        assert reply.accepted and starts == [reply.task_id]
        assert db.tasks()[0]['task_id'] == reply.task_id


def test_late_result_after_canceled_terminal(tmp_path, monkeypatch):
    with closing(RepairDB(str(tmp_path / 'cancel.db'))) as db:
        node = FakeNode(db=db)
        arm = arm_robot(monkeypatch, node)
        task = node.tasks.create(['part_A'], 'lift_1', [arm])
        db.task_created(task, task.seq)
        _, canceled, result = install_action(arm._pp)
        arm.guard = task.cancel_event.is_set
        runner = ScenarioRunner(node, task, [arm])
        with ThreadPoolExecutor(max_workers=1) as pool:
            running = pool.submit(arm._arm, object(), .25)
            assert wait_until(lambda: arm._goal is not None)
            task.cancel_event.set()
            arm.cancel()
            assert canceled.is_set() and running.result(timeout=2) is False
        runner._finish(TaskState.CANCELED, 'canceled after action timeout')
        before, = db.tasks()
        inventory = node.inventory.items['part_A']['count']
        reservations = node.reservations.snapshot()
        result.set_result(action_result(True, 'late success'))
        runner._finish(TaskState.SUCCESS, 'injected conflicting terminal callback')
        assert db.tasks() == [before] and before['state'] == 'CANCELED'
        assert node.tasks.to_msgs()[0].state == TaskState.CANCELED
        assert node.inventory.items['part_A']['count'] == inventory
        assert node.reservations.snapshot() == reservations


@pytest.mark.parametrize('fields', [
    {'items': []},
    {'items': [ItemRequest(item='not_in_catalog', count=1)]},
    {'items': [ItemRequest(item='part_A', count=1)], 'workplace': 'not_a_bay'},
])
def test_invalid_work_payload_does_not_admit(tmp_path, starts, fields):
    with closing(RepairDB(str(tmp_path / 'invalid.db'))) as db:
        core = AdmissionNode(db=db)
        before = core.inventory.items['part_A']['count']
        reply = core.on_work_request(WorkRequest.Request(**fields), WorkRequest.Response())
        assert not reply.accepted and not db.tasks() and not starts
        assert core.inventory.items['part_A']['count'] == before
