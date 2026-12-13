"""Regression boundaries added by the B02 repair candidate."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing

from fakes import FakeNode, wait_until
from repair_control.scenario_fsm import ScenarioRunner
from repair_database.db import RepairDB
from repair_interfaces.msg import RobotState, TaskState
from test_faults import action_result, arm_robot, install_action, ros  # noqa: F401
from test_equipment_locks import control as equipment_control


def test_arm_ownership_and_cancel_ack_keep_reservation_until_confirmation(ros):
    core = ros.core()
    robot = core.robots['robot1']
    sent, cancel_ack, result = install_action(robot._pp)
    robot.task_id = 'T001'
    with ThreadPoolExecutor(max_workers=1) as pool:
        worker = pool.submit(robot._arm, object(), .4)
        assert wait_until(lambda: robot._goal is not None)
        hold, = core.db.arm_holds()
        assert hold['task_id'] == robot.task_id
        assert robot._arm(object(), .01) is False and len(sent) == 1
        robot.cancel()
        assert cancel_ack.is_set() and not result.done()
        assert not robot.confirm_arm_stopped()
        assert worker.result(timeout=2) is False
    assert not core.mover.go(robot, 'stock')
    assert core.reservations.snapshot()[robot.home] == robot.id
    assert 'stock' not in core.reservations.snapshot()
    robot.task_id = ''
    assert not robot.available() and core.db.arm_holds() == [hold]
    result.set_result(action_result(True, 'late'))
    assert not robot.arm_safe and core.db.arm_holds() == [hold]
    assert robot.confirm_arm_stopped() and not core.db.arm_holds()


def test_old_core_result_cannot_release_new_arm_command(ros):
    original = ros.core()
    robot = original.robots['robot1']
    previous, _, late = install_action(robot._pp)
    assert not robot._arm(object(), .03)
    hold, = original.db.arm_holds()
    ros.remove(original)
    original.db.close()
    restarted = ros.core()
    recovered = restarted.robots['robot1']
    assert recovered.state == RobotState.FAILED and not recovered.arm_safe
    assert restarted.db.arm_holds() == [hold]
    assert restarted.reservations.snapshot()[hold['location']] == recovered.id
    assert not recovered._arm(object(), .03)
    assert recovered.confirm_arm_stopped()  # Test rig substitutes for the operator's physical inspection.
    sent, _, current_result = install_action(recovered._pp)
    with ThreadPoolExecutor(max_workers=1) as pool:
        worker = pool.submit(recovered._arm, object(), 2)
        assert wait_until(lambda: recovered._goal is not None)
        current, = restarted.db.arm_holds()
        assert current['command_id'] != hold['command_id']
        # A stale owner cannot release the new claim, even if it writes to the same DB.
        assert not restarted.db.release_arm(recovered.id, hold['command_id'])
        late.set_result(action_result(True, 'old session success'))
        assert not restarted.db.release_arm(recovered.id, hold['command_id'])
        assert restarted.db.arm_holds() == [current] and not worker.done()
        current_result.set_result(action_result(True))
        assert worker.result(timeout=3)
    assert len(previous) == len(sent) == 1
    assert recovered.arm_safe and not restarted.db.arm_holds()


def test_cancel_precedes_terminal_commit(tmp_path):
    with closing(RepairDB(str(tmp_path / 'task.db'))) as db:
        node = FakeNode(db=db)
        task = node.tasks.create(['part_A'], 'lift_1', [])
        db.task_created(task, task.seq)
        task.cancel_event.set()
        runner = ScenarioRunner(node, task, [])
        runner._finish(TaskState.SUCCESS, 'delayed success')
        first, = db.tasks()
        runner._finish(TaskState.SUCCESS, 'duplicate success')
        assert task.state == TaskState.CANCELED and db.tasks() == [first]
        assert first['state'] == 'CANCELED'


def test_lift_requires_current_confirmation_and_explicit_work_lock(tmp_path):
    path = tmp_path / 'lift.db'
    node, manager = equipment_control(path)
    with closing(node.db):
        lift = manager.items['lift_1']
        assert lift.position == 'unknown'
        assert not manager.command('car_1', 'exit', 'parking_2')[0]
        assert not manager.command('lift_1', 'lower')[0]
        assert manager.command('lift_1', 'confirm_stopped_raised')[0]
        assert not manager.command('car_1', 'exit', 'parking_2')[0]
        assert manager.command('lift_1', 'lower')[0]
        assert wait_until(lambda: not lift.busy() and lift.position == 'lowered')
        lift.client.online = False
        manager._check_lift_connections()
        lift.client.online = True
        assert not manager.command('car_1', 'exit', 'parking_2')[0]
        assert manager.command('lift_1', 'confirm_stopped_lowered')[0]
        node.tasks.active_in = lambda wp: 'T001' if wp == 'lift_1' else ''
        assert not manager.command('car_1', 'exit', 'parking_2')[0]
        node.tasks.active_in = lambda wp: ''
        assert manager.command('car_1', 'exit', 'parking_2')[0]
        assert wait_until(lambda: manager.items['car_1'].position == 'parking_2')
    restarted, recovered = equipment_control(path)
    with closing(restarted.db):
        assert recovered.items['lift_1'].position == 'unknown'
        assert not recovered.command('car_1', 'exit', 'parking_2')[0]


def test_restart_history_contains_terminal_states_without_replaying_work(ros):
    old = ros.core()
    for state in (TaskState.SUCCESS, TaskState.FAILED, TaskState.WORKING):
        task = old.tasks.create(['part_A'], 'lift_1', [old.robots['robot1']])
        old.db.task_created(task, task.seq)
        if state != TaskState.WORKING:
            ScenarioRunner(old, task, [])._finish(state, 'recorded')
    ros.remove(old)
    old.db.close()
    new = ros.core()
    assert not new.tasks.tasks and not new.tasks.active_in('lift_1')
    assert all(not robot.task_id for robot in new.robots.values())
    assert all(not equipment.client.calls for equipment in new.equipment.items.values())
    assert {msg.task_id: msg.state for msg in new.tasks.to_msgs()} == {
        'T001': TaskState.SUCCESS, 'T002': TaskState.FAILED, 'T003': TaskState.CANCELED}
    task = new.tasks.create(['part_A'], 'lift_1', [new.robots['robot1']])
    assert task.id == 'T004' and new.tasks.active_in('lift_1') == task.id
    assert new.tasks.to_msgs()[-1].state == TaskState.PREPARING


def test_arm_extension_opens_existing_v8_without_touching_rmf_schema(tmp_path):
    path = tmp_path / 'v8.db'
    with closing(RepairDB(str(path))) as db:
        db._exec('DROP TABLE arm_command_holds')  # Isolated old v8 fixture.
        rmf = db._all("SELECT name, sql FROM sqlite_master WHERE name LIKE 'rmf_%' ORDER BY name")
    with closing(RepairDB(str(path))) as db:
        assert db.schema_version == 8
        assert db._all("SELECT name, sql FROM sqlite_master WHERE name LIKE 'rmf_%' ORDER BY name") == rmf
        db.claim_arm('robot1', 'cmd', 'T001', 'stock')
        assert db.arm_holds()[0]['command_id'] == 'cmd'


def test_arm_storage_failure_never_dispatches(tmp_path, monkeypatch):
    with closing(RepairDB(str(tmp_path / 'arm.db'))) as db:
        node = FakeNode(db=db)
        robot = arm_robot(monkeypatch, node)
        sent, _, _ = install_action(robot._pp)
        db.claim_arm(robot.id, 'older-command', 'T001', 'stock')
        assert not robot._arm(object(), .01) and not sent
        assert not robot.arm_safe and not robot.confirm_arm_stopped()
        assert db.arm_holds()[0]['command_id'] == 'older-command'
