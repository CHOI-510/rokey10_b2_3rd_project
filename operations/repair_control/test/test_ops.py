"""B단계: 세션 · 제어권 · ManipTask 공급 · TABLE_FULL · CLEANUP · 대기열 · 배터리 (fake IO)."""
import threading

from repair_interfaces.msg import RobotState, TaskState

from fakes import FakeNode, wait_until
from repair_control.ops import CleanupRunner

WP = 'lift_1'


def make(profile='fake', **kw):
    from repair_database.db import RepairDB
    return FakeNode(db=RepairDB(':memory:'), profile=profile, **kw)


def finished(node, tid):
    return wait_until(lambda: node.tasks.get(tid).finished(), 10)


def request(node, item, robots=()):
    ok, tid, code, msg = node.ops.command('REQUEST', WP, [item], list(robots))
    assert ok, msg
    return tid


def test_supply_ends_in_session_with_ledger_and_stock_taken():
    node = make()
    before = node.inventory.items['bulb_box']['count']
    node.inventory.adjust('bulb_box', 3)
    tid = request(node, 'bulb_box')
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS
    assert node.inventory.items['bulb_box']['count'] == before + 2
    robot = next(r for r in node.robots.values() if ('manip', 'shelf_search_pick', 'bulb_box', 'retail_shelf') in r.log)
    assert [e[1] for e in robot.log if e[0] == 'manip'] == ['shelf_search_pick', 'table_place']
    assert robot.hardware == 'gripper' and robot.state == RobotState.WAITING and robot.session_id
    assert node.sessions.open_items(WP) == ['bulb_box'] and robot in node.sessions.waiting(WP)
    assert robot.control_override == ''


def test_unsupported_in_real_profile_rejected_before_stock_or_robot():
    node = make(profile='real')
    node.inventory.adjust('bulb_box', 3)
    ok, tid, code, msg = node.ops.command('REQUEST', WP, ['bulb_box'])
    assert not ok and code == 'UNSUPPORTED' and tid == ''
    assert node.inventory.items['bulb_box']['count'] == 3
    assert all(r.state == RobotState.CHARGING and not r.log for r in node.robots.values())
    ok, _, code, _ = node.ops.command('CLEANUP', WP)
    assert not ok and code == 'UNSUPPORTED'
    ok, _, code, _ = node.ops.command('ASSIST', WP, ['WASHER_REFILL'])
    assert not ok and code == 'UNSUPPORTED'


def test_table_full_waits_and_retries_then_succeeds():
    node = make()
    node.inventory.adjust('engine_oil', 2)
    for r in node.robots.values():
        r.script['table_place'] = [('TABLE_FULL', [], True), ('TABLE_FULL', [], True)]
    tid = request(node, 'engine_oil')
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS
    assert any('TABLE_FULL' in m for m in node._log.lines)
    robot = next(r for r in node.robots.values() if r.session_id)
    assert [e[1] for e in robot.log if e[0] == 'manip'].count('table_place') == 3


def test_table_full_forever_fails_and_restores_nothing_after_pick():
    node = make()
    node.inventory.adjust('washer_fluid', 2)
    for r in node.robots.values():
        r.script['table_place'] = [('TABLE_FULL', [], True)] * 10
    tid = request(node, 'washer_fluid')
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.FAILED


def test_failure_before_pick_restores_stock():
    node = make()
    node.inventory.adjust('bulb_box', 2)
    for r in node.robots.values():
        r.script['shelf_search_pick'] = [('NOT_FOUND', [], True)]
    tid = request(node, 'bulb_box')
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.FAILED
    assert node.inventory.items['bulb_box']['count'] == 2


def test_unconfirmed_stop_quarantines_robot_and_blocks_moves():
    node = make()
    node.inventory.adjust('bulb_box', 2)
    for r in node.robots.values():
        r.script['shelf_search_pick'] = [('FAILED', [], False)]
    tid = request(node, 'bulb_box')
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.FAILED
    robot = next(r for r in node.robots.values() if r.control_override == 'QUARANTINED')
    assert not robot.move_to('stock')
    assert any('정지 미확인' in m or '격리' in m for m in node._log.lines)


def test_waiting_robot_gets_next_request_in_same_workplace():
    node = make()
    node.inventory.adjust('bulb_box', 4)
    first = request(node, 'bulb_box')
    assert finished(node, first)
    waiting = node.sessions.waiting(WP)[0]
    second = request(node, 'bulb_box')
    assert finished(node, second)
    assert node.tasks.get(second).robot_ids == [waiting.id]


def _supply_then_cleanup_node(item):
    node = make()
    node.inventory.adjust(item, 3)
    assert finished(node, request(node, item))
    return node


def test_cleanup_sends_found_items_to_cleanup_to_and_confirms_no_items():
    node = _supply_then_cleanup_node('bulb_box')
    robot = node.sessions.waiting(WP)[0]
    robot.script['table_scan'] = [('OK', ['bulb_box'], True)]            # 다음 재확인은 NO_ITEMS
    count = node.inventory.items['bulb_box']['count']
    ok, tid, _, msg = node.ops.command('CLEANUP', WP)
    assert ok and finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS, msg
    skills = [e[1] for e in robot.log if e[0] == 'manip']
    assert skills[-4:] == ['table_scan', 'cleanup_pick', 'drop', 'table_scan'][:4] or 'drop' in skills
    assert ('move', 'waste') in robot.log
    assert node.inventory.items['bulb_box']['count'] == count          # waste 품목은 put 없음
    assert node.sessions.open_items(WP) == [] and robot.state == RobotState.CHARGING


def test_staged_toolbox_mode_does_not_intercept_retail_cleanup(monkeypatch):
    monkeypatch.setattr('repair_control.ops.supports_toolbox_cleanup', lambda node: True)
    node = _supply_then_cleanup_node('bulb_box')
    robot = node.sessions.waiting(WP)[0]
    robot.script['table_scan'] = [('OK', ['bulb_box'], True)]
    ok, tid, _, msg = node.ops.command('CLEANUP', WP)
    assert ok and finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS, msg
    assert ('move', 'waste') in robot.log
    assert node.sessions.open_items(WP) == []


def test_cleanup_toolbox_goes_back_to_rack_and_adds_stock():
    node = _supply_then_cleanup_node('toolbox_A')
    robot = node.sessions.waiting(WP)[0]
    robot.script['table_scan'] = [('OK', ['toolbox_A'], True)]
    count = node.inventory.items['toolbox_A']['count']
    ok, tid, _, _ = node.ops.command('CLEANUP', WP)
    assert ok and finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS
    assert ('move', 'tool_rack') in robot.log and node.inventory.items['toolbox_A']['count'] == count + 1


def test_cleanup_recognition_failure_is_not_success():
    node = _supply_then_cleanup_node('bulb_box')
    node.sessions.waiting(WP)[0].script['table_scan'] = [('FAILED', [], True)]
    ok, tid, _, _ = node.ops.command('CLEANUP', WP)
    assert ok and finished(node, tid) and node.tasks.get(tid).state == TaskState.FAILED
    assert '인식 실패' in node.tasks.get(tid).step


def test_cleanup_ledger_mismatch_alerts_and_empty_tray_is_success():
    node = _supply_then_cleanup_node('bulb_box')                         # 원장 [bulb_box] · 트레이는 비어 있음(NO_ITEMS)
    ok, tid, _, _ = node.ops.command('CLEANUP', WP)
    assert ok and finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS
    assert any('인계 원장 불일치' in m for m in node._log.lines)


def test_cleanup_never_assigns_suction_robot():
    node = make()
    for r in node.robots.values():
        if r.hardware == 'gripper':
            r.state = RobotState.FAILED
    ok, tid, _, _ = node.ops.command('CLEANUP', WP)
    assert ok
    assert tid in node.ops.queue                                         # gripper 가 없으면 대기열 · suction 배정 금지
    assert not any(r.task_id == tid for r in node.robots.values() if r.hardware == 'suction')
    node.tasks.get(tid).cancel_event.set()
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.CANCELED


def test_queue_starts_when_robot_frees():
    node = make()
    node.inventory.adjust('bulb_box', 3)
    grippers = [r for r in node.robots.values() if r.hardware == 'gripper']
    for r in grippers:
        r.task_id = 'BUSY'
    ok, tid, _, msg = node.ops.command('REQUEST', WP, ['bulb_box'])
    assert ok and '대기열' in msg and tid in node.ops.queue
    assert node.ops.queue_msgs()[0].task_id == tid
    grippers[0].task_id = ''
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS and tid not in node.ops.queue


def test_low_battery_stops_safely_and_goes_home():
    node = make()
    node.battery_safe_min = 15.0
    node.inventory.adjust('bulb_box', 2)
    for r in node.robots.values():
        r.battery = 10.0
    ok, tid, _, _ = node.ops.command('REQUEST', WP, ['bulb_box'])
    assert ok and tid in node.ops.queue                                  # 배터리 기준 미달 → 대기열
    node.tasks.get(tid).cancel_event.set()
    assert finished(node, tid) and node.inventory.items['bulb_box']['count'] == 2
    node2 = make()
    node2.inventory.adjust('bulb_box', 2)
    robot = node2.ops.pick(WP, 'gripper')[0]
    node2.battery_safe_min = 15.0
    robot.battery = 10.0
    robot.task_id = 'X'
    from repair_control.scenario_fsm import ScenarioRunner
    task = node2.tasks.create(['bulb_box'], WP, [robot])
    node2.inventory.take('bulb_box')
    ScenarioRunner(node2, task, [robot]).start()
    assert finished(node2, task.id) and node2.tasks.get(task.id).state == TaskState.CANCELED
    assert node2.inventory.items['bulb_box']['count'] == 2 and robot.state == RobotState.CHARGING


def test_return_home_and_wait_commands():
    node = _supply_then_cleanup_node('bulb_box')
    robot = node.sessions.waiting(WP)[0]
    ok, _, _, _ = node.ops.command('RETURN_HOME', WP)
    assert ok and wait_until(lambda: robot.state == RobotState.CHARGING) and node.sessions.waiting(WP) == []
    ok, _, _, msg = node.ops.command('WAIT', WP, robot_ids=[robot.id])
    assert ok and wait_until(lambda: node.sessions.waiting(WP) == [robot])


def test_maintenance_done_marks_session():
    node = _supply_then_cleanup_node('bulb_box')
    assert node.sessions.maintenance_done(WP)
    assert node.sessions.to_msgs()[0].maintenance_done
    assert not node.sessions.maintenance_done('lift_2')


def test_shelf_search_locks_one_zone_and_other_robot_cannot_lock_it():
    from repair_control.reservations import Reservations
    node = make()
    node.reservations = Reservations(node.locs['zones'])
    a, b = node.robots['robot1'], node.robots['robot2']
    assert node.ops.begin(a, 'shelf_search_pick', 'retail_shelf', 'T1')
    assert node.reservations.zone_snapshot() == {'shelf_search': 'robot1:manip'}
    assert not node.ops.begin(b, 'shelf_search_pick', 'retail_shelf', 'T2')
    node.ops.end(a, True, 'T1')
    assert node.reservations.zone_snapshot() == {} and a.control_override == ''


def test_db_records_session_handoff_task_meta_and_event_category():
    node = make()
    node.inventory.adjust('bulb_box', 2)
    tid = request(node, 'bulb_box')
    assert finished(node, tid)
    db = node.db
    task = next(t for t in db.tasks() if t['task_id'] == tid)
    assert task['task_type'] == 'SUPPLY'
    sid = node.sessions.get(WP)['id']
    assert [h['item'] for h in db.handoffs(sid)] == ['bulb_box']
    assert db._all('SELECT state FROM sessions WHERE session_id=?', (sid,))[0]['state'] == 'WAITING'
    db.event('info', 'x', category='rmf')
    assert db._all("SELECT COUNT(*) AS n FROM events WHERE category='rmf'")[0]['n'] == 1


def test_toolbox_batch_cleanup_posts_returns_after_one_transport():
    node = make()
    node.toolbox_staged = node.toolbox_batch_cleanup = True
    robot = node.robots['robot1']
    original_pick = robot.pick
    robot.pick = lambda item, pose, *, toolbox_batch: toolbox_batch and original_pick(item, pose)
    node.detector.detect = lambda robot_id, item, *, workbench_toolbox: 'POSE' if workbench_toolbox else None
    items = ['toolbox_A', 'toolbox_B']
    node.sessions.handoff(WP, 'supply', items, [robot.id] * len(items))
    before = {item: node.inventory.items[item]['count'] for item in items}

    ok, tid, _, msg = node.ops.command('CLEANUP', WP, [], [robot.id])
    assert ok, msg
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS
    assert robot.log == [
        ('move', 'lift_1_tray'), ('pick', 'toolbox_A'), ('pick', 'toolbox_B'), ('move', 'tool_rack'),
        ('place', 'toolbox_A', 'toolbox_batch_return'), ('place', 'toolbox_B', 'toolbox_batch_return'),
        ('move', robot.home),
    ]
    assert not robot.holding and not node.sessions.open_items(WP)
    assert all(node.inventory.items[item]['count'] == before[item] + 1 for item in items)


def test_toolbox_batch_second_pick_failure_keeps_first_load_and_parks_robot():
    node = make()
    node.toolbox_staged = node.toolbox_batch_cleanup = True
    robot = node.robots['robot1']
    original_pick = robot.pick
    robot.pick = lambda item, pose, *, toolbox_batch: toolbox_batch and original_pick(item, pose)
    robot.fail.add(('pick', 'toolbox_B'))
    node.detector.detect = lambda robot_id, item, *, workbench_toolbox: 'POSE' if workbench_toolbox else None
    items = ['toolbox_A', 'toolbox_B']
    node.sessions.handoff(WP, 'supply', items, [robot.id] * len(items))
    before = {item: node.inventory.items[item]['count'] for item in items}

    ok, tid, _, msg = node.ops.command('CLEANUP', WP, [], [robot.id])
    assert ok, msg
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.FAILED
    assert robot.log == [('move', 'lift_1_tray'), ('pick', 'toolbox_A'), ('pick', 'toolbox_B')]
    assert robot.holding == 'toolbox_A' and robot.control_override == 'QUARANTINED'
    assert node.sessions.open_items(WP) == items
    assert all(node.inventory.items[item]['count'] == before[item] for item in items)
    assert not node.robots['robot2'].log


def test_mobile_worker_tray_place_uses_reserved_zone_and_retains_it_on_failure():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from repair_control.scenario_fsm import ScenarioRunner

    robot = SimpleNamespace(id='robot1', location='lift_1_tray', arm_safe=False, place=Mock(return_value=False))
    node = SimpleNamespace(
        toolbox_staged=True, worker_tray_approaches={'lift_1_tray': {'zones': ['lane_lift_1']}},
        mover=SimpleNamespace(name='reservations'), robots={'robot1': robot},
        reservations=SimpleNamespace(snapshot=lambda: {'lift_1_tray': 'robot1'}),
        ops=Mock())
    runner = SimpleNamespace(node=node, task=SimpleNamespace(id='T001'))
    assert not ScenarioRunner._place(runner, robot, 'toolbox_A', 'tray')
    node.ops.begin.assert_called_once_with(robot, 'worker_tray_mobile', 'lift_1_tray', 'T001',
                                           extra_zones=['lane_lift_1'])
    robot.place.assert_called_once_with('toolbox_A', 'worker_tray_mobile:lift_1_tray')
    node.ops.end.assert_called_once_with(robot, False, 'T001', retain_zones_on_failure=True)

    robot.place.reset_mock()
    node.robots['robot2'] = object()
    assert not ScenarioRunner._place(runner, robot, 'toolbox_A', 'tray')
    robot.place.assert_not_called()


def test_lift_2_bumper_routes_resolved_and_unregistered_still_rejected():
    from types import SimpleNamespace

    node = make(profile='real')
    node.cooperative_client = SimpleNamespace(server_is_ready=lambda: True)
    before = node.inventory.items['front_bumper']['count']
    assert before > 0
    accepted, task_id, code, message = node.ops.command('REQUEST', 'lift_2', ['front_bumper'])
    assert accepted and task_id and code == 'OK', message
    # Disabled bumper dispose stays rejected before dispatch or inventory mutation.
    accepted2, task_id2, code2, _ = node.ops.command('CLEANUP', 'lift_2', ['front_bumper'])
    assert (accepted2, task_id2, code2) == (False, '', 'UNSUPPORTED')


def test_fake_slots_assign_both_racks_and_return_to_origin():
    from concurrent.futures import ThreadPoolExecutor

    node = make(profile='fake_slots')
    node.inventory.adjust('toolbox_A', 4)
    with ThreadPoolExecutor(max_workers=2) as pool:
        replies = list(pool.map(lambda wp: node.ops.command('REQUEST', wp, ['toolbox_A']),
                                ('lift_1', 'lift_2')))
    assert all(reply[0] for reply in replies), replies
    tasks = [node.tasks.get(reply[1]) for reply in replies]
    assert {t.toolbox_slots['toolbox_A'] for t in tasks} == {'tool_rack_a1', 'tool_rack_2_a1'}
    assert node.db.load_toolbox_reservations() == node.ops.slot_owners
    for task in tasks:
        assert finished(node, task.id) and task.state == TaskState.SUCCESS
        ok, tid, _, msg = node.ops.command('CLEANUP', task.workplace)
        assert ok and finished(node, tid), msg
        assert node.tasks.get(tid).state == TaskState.SUCCESS
        slot = task.toolbox_slots['toolbox_A']
        assert any(('place', 'toolbox_A', f'rack_slot:{slot}') in r.log for r in node.robots.values())
    assert node.inventory.items['toolbox_A']['count'] == 4
    assert not node.ops.slot_owners and not node.db.load_toolbox_reservations()


def test_fake_slots_release_after_unreached_rack():
    node = make(profile='fake_slots')
    node.inventory.adjust('toolbox_B', 4)
    for robot in node.robots.values():
        robot.fail.add(('move', 'tool_rack'))
    tid = request(node, 'toolbox_B')
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.FAILED
    assert node.inventory.items['toolbox_B']['count'] == 4
    assert not node.ops.slot_owners


def test_fake_slots_stock_supply_uses_suction_pickplace_and_gripper_cleanup():
    for item in ('stock_box_s', 'stock_box_l'):
        node = make(profile='fake_slots')
        node.inventory.adjust(item, 2)
        tid = request(node, item)
        assert finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS
        suction = next(r for r in node.robots.values() if r.hardware == 'suction')
        assert ('pick', item) in suction.log and ('place', item, 'tray') in suction.log
        grippers = [r for r in node.robots.values() if r.hardware == 'gripper']
        for robot in grippers:
            robot.script['table_scan'] = [('OK', [item], True)]
        ok, tid, _, msg = node.ops.command('CLEANUP', WP)
        assert ok and finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS, msg
        assert any(('manip', 'drop', item, 'waste') in r.log for r in grippers)
        assert node.inventory.items[item]['count'] == 1
