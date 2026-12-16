"""feat-20 · 관제 쪽 DB 안정화.

- 작업 등록 + 재고 차감 한 트랜잭션 (실패하면 메모리 · DB 둘 다 그대로)
- 기록 쓰기 실패가 로봇 작업을 실패로 만들지 않음
- 장소 대기(waits) 기록: 로봇 점유 · 장비 구역 잠금 · 취소 · 막히지 않은 이동
"""
import threading
import time

import pytest
from fakes import FakeNode, wait_until
from repair_interfaces.msg import TaskState

from repair_database.db import RepairDB
from repair_control.reservations import Reservations, go
from repair_control.scenario_fsm import ScenarioRunner


def _request(n, items):
    """control_node.on_work_request 와 같은 순서 (ROS 없이)."""
    robots = n.allocator.pick(n.robots, len(items))
    task = n.tasks.create(items, 'lift_1', robots)
    try:
        n.inventory.take_all(items, persist=lambda c: n.db.task_created(task, task.seq, stock=c))
    except Exception:
        n.tasks.discard(task.id)
        raise
    for r in robots:
        r.task_id = task.id
    return task, robots


def test_request_writes_task_and_stock_together():
    n = FakeNode(db=RepairDB(':memory:'))
    task, _ = _request(n, ['part_A', 'driver'])
    inv = {r['item']: r['count'] for r in n.db._all('SELECT item, count FROM inventory')}
    assert inv['part_A'] == n.inventory.items['part_A']['count']
    assert inv['driver'] == n.inventory.items['driver']['count']
    assert n.db.tasks()[0]['task_id'] == task.id
    assert {r['robot_id'] for r in n.db._all('SELECT robot_id FROM task_robots')} == set(task.robot_ids)


def test_failed_registration_leaves_everything_unchanged():
    n = FakeNode(db=RepairDB(':memory:'))
    before_mem = n.inventory.items['part_A']['count']
    n.db._exec('DROP TABLE task_items')                                  # 등록이 실패하는 상황
    with pytest.raises(Exception):
        _request(n, ['part_A'])
    assert n.inventory.items['part_A']['count'] == before_mem            # 메모리 재고 그대로
    assert n.db._all("SELECT count FROM inventory WHERE item='part_A'")[0]['count'] == before_mem
    assert n.db.tasks() == [] and n.tasks.tasks == {}                    # 작업도 없음


def test_record_failure_does_not_fail_the_robot():
    """단계 기록이 실패해도 로봇 작업은 성공으로 끝난다 (예전엔 '내부 오류' 로 FAILED)."""
    errors = []
    n = FakeNode(db=RepairDB(':memory:', on_error=errors.append))
    task, robots = _request(n, ['part_A'])
    n.db._exec('DROP TABLE task_steps')
    ScenarioRunner(n, task, robots).start()
    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    task.done_event.set()
    assert wait_until(lambda: task.finished())
    assert task.state == TaskState.SUCCESS
    assert n.db.write_errors > 0 and errors
    assert n.db.tasks()[0]['state'] == 'SUCCESS'                         # 작업 이력은 정상 기록


def test_db_closed_mid_task_does_not_crash():
    n = FakeNode(db=RepairDB(':memory:'), move_time=0.02)
    task, robots = _request(n, ['part_A'])
    ScenarioRunner(n, task, robots).start()
    time.sleep(0.05)
    n.db.close()                                                         # 종료 중 흉내
    assert wait_until(lambda: task.state == TaskState.ASSISTING)
    task.done_event.set()
    assert wait_until(lambda: task.finished())
    assert task.state == TaskState.SUCCESS


def test_blocked_by_robot_records_wait():
    n = FakeNode(db=RepairDB(':memory:'))
    r1, r2 = n.robots['robot1'], n.robots['robot2']
    r2.task_id = 'T009'
    assert n.reservations.try_acquire('stock', r1.id)
    out = {}
    th = threading.Thread(target=lambda: out.setdefault('ok', go(n, r2, 'stock')))
    th.start()
    time.sleep(0.8)
    n.reservations.release_all(r1.id)
    th.join(5)
    assert out['ok'] is True
    w = n.db._all('SELECT * FROM waits')
    assert len(w) == 1
    assert (w[0]['location'], w[0]['robot_id'], w[0]['holder'], w[0]['task_id'], w[0]['outcome']) == \
        ('stock', 'robot2', 'robot1', 'T009', 'acquired')
    assert 0.5 <= w[0]['ended_at'] - w[0]['started_at'] < 3.0


def test_blocked_by_equipment_zone_records_wait():
    n = FakeNode(db=RepairDB(':memory:'))
    n.reservations = Reservations(n.locs.get('zones'))
    for r in n.robots.values():
        n.reservations.try_acquire(r.home, r.id)
    ok, why = n.reservations.lock_zones(['lane_lift_1'], 'car_1', [])   # 차량이 정비구역 1 진입로 사용
    assert ok, why
    out = {}
    th = threading.Thread(target=lambda: out.setdefault('ok', go(n, n.robots['robot2'], 'lift_1_tray')))
    th.start()
    time.sleep(0.8)
    n.reservations.unlock_zones('car_1')
    th.join(5)
    assert out['ok'] is True
    w = n.db._all('SELECT * FROM waits')[0]
    assert w['location'] == 'lift_1_tray' and w['holder'].startswith('car_1') and w['outcome'] == 'acquired'


def test_canceled_wait_is_closed():
    n = FakeNode(db=RepairDB(':memory:'))
    n.reservations.try_acquire('stock', 'robot1')
    stop = threading.Event()

    def check():
        if stop.is_set():
            raise RuntimeError('취소')

    err = {}

    def run():
        try:
            go(n, n.robots['robot2'], 'stock', check)
        except RuntimeError as ex:
            err['ex'] = ex

    th = threading.Thread(target=run)
    th.start()
    assert wait_until(lambda: n.db._all('SELECT * FROM waits'))
    stop.set()
    th.join(5)
    assert 'ex' in err
    assert n.db._all('SELECT outcome FROM waits')[0]['outcome'] == 'canceled'


def test_free_place_records_no_wait():
    n = FakeNode(db=RepairDB(':memory:'))
    assert go(n, n.robots['robot1'], 'stock')
    assert n.db._all('SELECT * FROM waits') == []


def test_two_robots_same_stock_in_a_real_cycle():
    """두 작업이 같은 창고를 쓰면 하나는 기다리고, 그 대기가 기록된다 (fake 로 한 사이클)."""
    n = FakeNode(db=RepairDB(':memory:'), move_time=0.3)
    t1, r1 = _request(n, ['part_A'])
    t2, r2 = _request(n, ['part_A'])
    for t, rs in ((t1, r1), (t2, r2)):
        ScenarioRunner(n, t, rs).start()
    assert wait_until(lambda: t1.state == TaskState.ASSISTING and t2.state == TaskState.ASSISTING, 15)
    w = n.db._all("SELECT * FROM waits WHERE location='stock'")
    assert len(w) >= 1 and w[0]['outcome'] == 'acquired'
    for t in (t1, t2):
        t.done_event.set()
    assert wait_until(lambda: t1.finished() and t2.finished(), 20)
