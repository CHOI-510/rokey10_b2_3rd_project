"""시나리오 실행기 — 작업장 대기(stay) · 바로 복귀(return) 한 사이클 · 트레이 대기 · 실패 · 취소 · 비상정지."""
import time

from fakes import FakeNode, wait_until
from repair_interfaces.msg import RobotState, TaskState

from repair_common import names
from repair_control.scenario_fsm import ScenarioRunner

FINAL = (TaskState.SUCCESS, TaskState.FAILED, TaskState.CANCELED)


def start(node, items, requested=None):
    robots = node.allocator.pick(node.robots, len(items), requested)
    task = node.tasks.create(items, 'lift_1', robots)
    for i in items:
        node.inventory.take(i)
    for r in robots:
        r.task_id = task.id
    ScenarioRunner(node, task, robots).start()
    return task, robots


def return_mode(node):
    node.locs['scenario'] = {'after_deliver': 'return'}
    return node


NEW_ITEM_STOCK = dict.fromkeys(
    (names.TOOL_SET_A, names.TOOL_SET_B, names.BULB_BOX, names.ENGINE_OIL, names.WASHER_FLUID,
     names.STOCK_BOX_S, names.STOCK_BOX_L), 0,
)


def counts(node):
    return {k: v['count'] for k, v in node.inventory.items.items()}


def all_home(node):
    return all(r.state == RobotState.CHARGING and r.location == r.home and r.task_id == ''
               for r in node.robots.values())


def test_stay_cycle_same_robots_wait_then_collect():
    n = FakeNode()
    task, (r1, r2) = start(n, ['part_A', 'driver'])

    assert wait_until(lambda: task.state == TaskState.ASSISTING)            # 동기화 ①
    for r, park in ((r1, 'bumper_rack_park_1'), (r2, 'bumper_rack_park_2')):
        assert r.location == park and r.state == RobotState.WAITING and r.task_id == task.id
        assert not r.available()                                            # 대기 중엔 다른 작업에 안 잡힘
    assert n.reservations.snapshot()['bumper_rack_park_1'] == r1.id
    assert '작업장 대기' in task.step

    task.done_event.set()
    assert wait_until(lambda: task.state == TaskState.SUCCESS)              # 동기화 ②
    assert r1.log[r1.log.index(('move', 'bumper_rack_park_1')) + 1] == ('move', 'lift_1_tray')   # 같은 로봇이 회수
    assert ('place', 'waste', 'bin') in r1.log and ('place', 'driver', 'rack') in r2.log
    for r in n.robots.values():
        if r not in (r1, r2):
            assert r.log == []                                              # 다른 로봇은 안 움직임
    assert all_home(n)
    assert counts(n) == {'part_A': 4, 'driver': 2, 'wrench': 2, 'socket_wrench': 2, 'front_bumper': 1, **NEW_ITEM_STOCK}


def test_stay_cancel_while_assisting_sends_parked_robots_home():
    n = FakeNode()
    task, (r1,) = start(n, ['part_A'])
    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    assert r1.location == 'bumper_rack_park_1'
    task.cancel_event.set()
    assert wait_until(lambda: task.state == TaskState.CANCELED)
    assert wait_until(lambda: all_home(n))


def test_stay_delivery_failure_sends_parked_robot_home():
    n = FakeNode(detect_fail={'driver'})
    task, (r1, r2) = start(n, ['part_A', 'driver'])
    assert wait_until(lambda: task.state in FINAL)
    assert task.state == TaskState.FAILED
    assert ('move', 'bumper_rack_park_1') in r1.log                              # 먼저 대기 칸에 갔다가
    assert wait_until(lambda: r1.state == RobotState.CHARGING and r1.task_id == '')   # 충전소로
    assert r2.state == RobotState.FAILED


def test_return_mode_drop_and_go_then_new_robots_collect():
    n = return_mode(FakeNode())
    task, (r1, r2) = start(n, ['part_A', 'driver'])

    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    assert wait_until(lambda: all_home(n))                        # 두고 바로 복귀 → 정비 중엔 로봇 없음
    assert ('place', 'part_A', 'tray') in r1.log and ('place', 'driver', 'tray') in r2.log

    task.done_event.set()                                         # 작업자 정비 완료 → 회수 배정
    assert wait_until(lambda: task.state == TaskState.SUCCESS)
    logs = r1.log + r2.log
    for step in [('pick', 'waste'), ('move', 'waste'), ('place', 'waste', 'bin'),
                 ('move', 'tool_rack'), ('place', 'driver', 'rack')]:
        assert step in logs
    assert all_home(n)
    assert counts(n) == {'part_A': 4, 'driver': 2, 'wrench': 2, 'socket_wrench': 2, 'front_bumper': 1, **NEW_ITEM_STOCK}                # 부품 출고 · 드라이버 반납
    assert set(n.reservations.snapshot()) == {r.home for r in n.robots.values()}


def test_busy_tray_makes_robot_wait_at_wait_point():
    n = FakeNode()
    n.reservations.try_acquire('lift_1_tray', 'someone')          # 트레이를 다른 로봇이 쓰는 중
    task, (r1,) = start(n, ['part_A'])
    assert wait_until(lambda: ('move', 'lift_1_wait') in r1.log)
    time.sleep(0.3)
    assert ('move', 'lift_1_tray') not in r1.log and r1.state == RobotState.WAITING
    n.reservations.release_all('someone')
    assert wait_until(lambda: task.state == TaskState.ASSISTING, 3.0)
    assert ('move', 'lift_1_tray') in r1.log


def test_only_one_robot_owns_a_place():
    n = FakeNode()
    assert n.reservations.try_acquire('stock', 'robot1')
    assert not n.reservations.try_acquire('stock', 'robot2')
    n.reservations.release_all('robot1')
    assert n.reservations.try_acquire('stock', 'robot2')


def test_detect_failure_fails_task_and_restores_stock():
    n = FakeNode(detect_fail={'driver'})
    task, (r1, r2) = start(n, ['part_A', 'driver'])
    assert wait_until(lambda: task.state in FINAL)
    assert task.state == TaskState.FAILED
    assert r2.state == RobotState.FAILED                          # 실패한 로봇은 그 자리 (작업자 확인)
    assert wait_until(lambda: r1.state == RobotState.CHARGING)
    assert counts(n) == {'part_A': 4, 'driver': 2, 'wrench': 2, 'socket_wrench': 2, 'front_bumper': 1, **NEW_ITEM_STOCK}                # 못 집은 드라이버는 재고 되돌림
    assert sum('재시도' in line for line in n.get_logger().lines) == 2


def test_cancel_during_delivery_sends_robots_home_and_restores_stock():
    n = FakeNode(move_time=0.5)
    task, robots = start(n, ['part_A', 'driver'])
    time.sleep(0.1)
    task.cancel_event.set()
    for r in robots:
        r.cancel()
    assert wait_until(lambda: task.state in FINAL)
    assert task.state == TaskState.CANCELED
    assert wait_until(lambda: all_home(n), 5.0)
    assert counts(n) == {'part_A': 5, 'driver': 2, 'wrench': 2, 'socket_wrench': 2, 'front_bumper': 1, **NEW_ITEM_STOCK}


def test_cancel_while_assisting():
    n = FakeNode()
    task, _ = start(n, ['part_A'])
    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    task.cancel_event.set()
    assert wait_until(lambda: task.state == TaskState.CANCELED)


def test_return_mode_waits_for_free_robot():
    n = return_mode(FakeNode())
    task, _ = start(n, ['part_A'])
    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    assert wait_until(lambda: all_home(n))
    for r in n.robots.values():
        r.task_id = 'OTHER'                                       # 모두 다른 작업 중
    task.done_event.set()
    assert wait_until(lambda: task.state == TaskState.ALLOCATING)
    n.robots['robot3'].task_id = ''
    assert wait_until(lambda: task.state == TaskState.SUCCESS)
    assert ('pick', 'waste') in n.robots['robot3'].log


def test_estop_pauses_and_resumes_same_step():
    n = FakeNode()
    n.estop = True
    task, (r1,) = start(n, ['part_A'])
    time.sleep(0.2)
    assert r1.log == []                                           # 비상정지 중엔 아무것도 안 함
    n.estop = False
    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    task.done_event.set()
    assert wait_until(lambda: task.state == TaskState.SUCCESS)


def test_two_tasks_same_bay_do_not_deadlock():
    """PR #17 리뷰: 같은 정비구역 두 건 → 두 번째 로봇이 대기 칸을 기다리며 트레이를 막아 교착.
    접수는 관제가 막지만(active_in), 들어와도 두 번째 로봇은 복귀하고 회수는 재배정돼야 한다."""
    n = FakeNode()
    t1, (r1, r2) = start(n, ['part_A', 'driver'])
    assert wait_until(lambda: t1.state == TaskState.ASSISTING)
    assert n.tasks.active_in('lift_1') == t1.id
    t2, (r3,) = start(n, ['driver'], ['robot3'])
    assert wait_until(lambda: t2.state == TaskState.ASSISTING)
    assert wait_until(lambda: r3.location == r3.home and r3.task_id == '')   # 대기 대신 복귀
    t1.done_event.set()
    assert wait_until(lambda: t1.state == TaskState.SUCCESS)                 # 첫 작업은 막히지 않음
    t2.done_event.set()
    assert wait_until(lambda: t2.state == TaskState.SUCCESS)                 # 두 번째는 재배정 회수
    assert n.tasks.active_in('lift_1') == ''
