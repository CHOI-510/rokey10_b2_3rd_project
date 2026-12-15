"""L3-B: RMF Dispatcher 입찰 배정 (allocator:=rmf_bid) · RMF 통신은 가짜, 원장은 실제 SQLite."""
import threading
import time
from types import SimpleNamespace

import pytest
from fakes import FakeNode, wait_until

from repair_common.config_loader import load_locations, location_xyyaw
from repair_control import rmf_backend
from repair_control.allocator import run_bid
from repair_control.reservations import Reservations
from repair_database.db import RepairDB


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    for name, value in (('STILL_SEC', 0.02), ('STOP_CONFIRM_SEC', 0.3), ('POLL', 0.005), ('RESPONSE_SEC', 0.2)):
        monkeypatch.setattr(rmf_backend, name, value)


class BidIo:
    """Dispatcher + fleet adapter 흉내: dispatch 를 받으면 queued, delay 뒤 choose() 로 고른 로봇에 underway."""

    def __init__(self, node, delay=0.0):
        self.node, self.delay, self.sent, self.log = node, delay, [], []
        self.replies, self.state, self.who, self.at = {}, {}, {}, {}
        self.xy = {rid: location_xyyaw(node.locs, r.home)[:2] for rid, r in node.robots.items()}
        self.choose = lambda: None
        self.eligible = []

    def ready(self):
        return True

    def standard_traffic_ready(self):
        return True

    def enable_dispatch(self):
        pass

    def publish_eligible(self, robots):
        self.eligible.append(list(robots))

    def send(self, payload, request_id=None):
        self.sent.append(payload)
        if payload['type'] == 'dispatch_task_request':
            booking = f'compose.dispatch-{len(self.replies) + 1}'
            self.replies[request_id], self.state[booking], self.at[booking] = booking, 'queued', time.monotonic()
            self.log.append(('sent', booking))
        elif payload['type'] == 'cancel_task_request':
            self.state[payload['task_id']] = 'canceled'
        return request_id

    def response(self, request_id):
        booking = self.replies.get(request_id)
        return {'success': True, 'state': {'booking': {'id': booking}}} if booking else None

    def status(self, booking):
        if self.state.get(booking) == 'queued' and time.monotonic() >= self.at[booking] + self.delay:
            who = self.choose()
            if who:
                self.who[booking], self.state[booking] = who, 'underway'
                self.log.append(('underway', booking, who))
        return self.state.get(booking, '')

    def assigned(self, booking):
        return self.who.get(booking)

    def action_active(self, rid):
        return False

    def pose(self, rid):
        return self.xy.get(rid)

    def cancel_motion(self, rid):
        pass

    def complete(self, booking, loc):
        self.state[booking] = 'completed'
        self.xy[self.who[booking]] = location_xyyaw(self.node.locs, loc)[:2]


def make_bid(tmp_path, delay=0.0):
    node = FakeNode(db=RepairDB(str(tmp_path / 'bid.db')))
    node.reservations = Reservations(load_locations().get('zones'))
    for r in node.robots.values():
        node.reservations.try_acquire(r.home, r.id)
    io = BidIo(node, delay)
    node.mover = rmf_backend.RmfBackend(node, io=io)
    node.mover.allowed_waypoints = set(node.locs['locations'])
    node.mover.enable_bid(0.5)
    io.choose = lambda: next(iter(io.eligible[-1]), None) if io.eligible else None  # commission: 발행한 로봇만 입찰
    return node, io


def task_for(node, item='driver'):
    return node.tasks.create([item], 'lift_1', [])


def rows(node):
    return [(r['robot_id'], r['final_status'], r['released_at'])
            for r in node.db._all('SELECT robot_id, final_status, released_at FROM rmf_requests ORDER BY created_at')]


def test_bid_assigns_robot_and_adopts_first_leg(tmp_path):
    node, io = make_bid(tmp_path)
    task = task_for(node)
    robot, booking = node.mover.dispatch(task, 'tool_rack', lambda: None)
    assert robot.task_id == task.id and booking == 'compose.dispatch-1'
    assert io.sent[0]['type'] == 'dispatch_task_request' and 'robot' not in io.sent[0]
    assert rows(node) == [(robot.id, None, None)]                          # '*' → 배정 로봇
    assert robot.id in node.reservations.transit and node.reservations.snapshot()['tool_rack'] == robot.id
    io.complete(booking, 'tool_rack')
    assert node.mover.adopt(robot, 'tool_rack', booking, lambda: None)
    assert robot.location == 'tool_rack' and rows(node)[0][1] == 'completed'
    assert not node.reservations.transit


def test_busy_robot_chosen_is_canceled_and_released(tmp_path):
    node, io = make_bid(tmp_path)
    busy = node.robots['robot1']
    io.choose = lambda: busy.id
    busy.task_id = 'T999'                                                   # 관제 기준으로 바쁨
    assert node.mover.dispatch(task_for(node), 'tool_rack', lambda: None) is None
    assert io.state['compose.dispatch-1'] == 'canceled'
    assert rows(node)[0][0] == '*' and rows(node)[0][1] == 'canceled' and rows(node)[0][2] is not None
    assert not node.reservations.transit and 'tool_rack' not in node.reservations.snapshot()


def test_timeout_cancels_then_falls_back(tmp_path):
    node, io = make_bid(tmp_path)
    io.choose = lambda: None                                                # 아무도 배정되지 않음
    t0 = time.monotonic()
    assert node.mover.dispatch(task_for(node), 'tool_rack', lambda: None) is None
    assert 0.5 <= time.monotonic() - t0 < 2.0
    assert io.sent[-1] == {'type': 'cancel_task_request', 'task_id': 'compose.dispatch-1'}
    assert rows(node)[0][1] == 'canceled' and not node.reservations.transit


def test_one_bid_at_a_time_two_requests_half_second_apart(tmp_path):
    node, io = make_bid(tmp_path, delay=0.8)
    node.mover.bid['timeout'] = 3.0
    results = {}

    def bid(name):
        results[name] = node.mover.dispatch(task_for(node), 'retail_shelf_wait' if name == 'a' else 'stock_wait',
                                            lambda: None)

    first = threading.Thread(target=bid, args=('a',))
    first.start()
    time.sleep(0.5)
    second = threading.Thread(target=bid, args=('b',))
    second.start()
    first.join(5)
    second.join(5)
    a, b = results['a'][0], results['b'][0]
    assert a.id != b.id                                                     # 서로 다른 로봇
    order = [e[0] for e in io.log]
    assert order == ['sent', 'underway', 'sent', 'underway']                # 두 번째는 첫 배정 확정 뒤에 보냄


def test_unassigned_row_is_not_counted_as_a_robot(tmp_path):
    node, io = make_bid(tmp_path)
    io.choose = lambda: None
    hold = threading.Thread(target=node.mover.dispatch, args=(task_for(node), 'tool_rack', lambda: None))
    hold.start()
    assert wait_until(lambda: rows(node) and rows(node)[0][0] == '*')
    ledger = node.mover.ledger
    ledger.register('direct', {'type': 'robot_task_request'}, node.mover.scope, 'robot1', 'stock')
    assert ledger.claim('direct')                                           # 중복 검사: '*' 는 robot1 이 아니다
    assert node.robots['robot1'].available() and 'robot1' in node.mover.eligible()   # 바쁨 검사
    assert '*' not in ledger.last_bookings(node.mover.scope) or '*' not in node.robots
    hold.join(3)
    links = node.db._all("SELECT robot_id FROM task_robots")
    assert all(row['robot_id'] != '*' for row in links)                     # 리포트 · DB 추출
    assert not ledger.assign('direct', 'robot2')                            # 배정은 '*' 행만


def test_assign_refused_when_robot_has_open_request(tmp_path):
    node, io = make_bid(tmp_path)
    ledger, scope = node.mover.ledger, node.mover.scope
    ledger.register('open', {'type': 'robot_task_request'}, scope, 'robot1', 'stock')
    assert ledger.claim('open')
    ledger.register('bid', {'type': 'dispatch_task_request'}, scope, '*', 'tool_rack')
    assert ledger.claim('bid')
    assert not ledger.assign('bid', 'robot1') and ledger.assign('bid', 'robot2')


def test_eligible_snapshot_excludes_busy_robots_and_publishes_on_change(tmp_path):
    node, io = make_bid(tmp_path)
    node.mover.publish_eligible()
    node.mover.publish_eligible()
    node.robots['robot1'].task_id = 'T1'
    node.mover.publish_eligible()
    assert len(io.eligible) == 2 and 'robot1' in io.eligible[0] and 'robot1' not in io.eligible[1]


def test_task_state_assigned_to_is_kept():
    import json
    io = rmf_backend.RmfIo.__new__(rmf_backend.RmfIo)
    io._tasks, io._labels, io._finished, io._assigned, io.on_replay = {}, {}, {}, {}, None
    io._on_task(SimpleNamespace(data=json.dumps({'booking': {'id': 'compose.dispatch-1'}, 'status': 'queued',
                                                 'assigned_to': {'group': 'repair', 'name': 'robot2'}})))
    assert io.assigned('compose.dispatch-1') == 'robot2' and io.status('compose.dispatch-1') == 'queued'


# ── run_bid: 입찰 → adopt → FSM / 실패면 own
def test_run_bid_success_and_own_fallback():
    node = FakeNode()
    started, adopted = [], []
    robot = node.robots['robot2']
    node.mover = SimpleNamespace(dispatch=lambda t, loc, check: (robot, 'b1'),
                                 adopt=lambda r, loc, b, check: adopted.append((r.id, loc, b)) or True)
    task = node.tasks.create(['driver'], 'lift_1', [])
    run_bid(node, task, started.append, lambda note: None)
    assert adopted == [('robot2', 'tool_rack', 'b1')] and started == [[robot]] and task.robot_ids == ['robot2']

    node.mover = SimpleNamespace(dispatch=lambda t, loc, check: None)
    task = node.tasks.create(['driver'], 'lift_1', [])
    run_bid(node, task, started.append, lambda note: None)
    assert len(started) == 2 and started[1][0].task_id == task.id           # own 배정


def test_run_bid_canceled_restocks():
    node = FakeNode()
    node.mover = SimpleNamespace(dispatch=lambda t, loc, check: None)
    for r in node.robots.values():
        r.task_id = 'busy'
    task = node.tasks.create(['driver'], 'lift_1', [])
    before = node.inventory.items['driver']['count']
    failed = []
    threading.Timer(0.2, task.cancel_event.set).start()
    run_bid(node, task, lambda rs: None, failed.append)
    assert failed and node.inventory.items['driver']['count'] == before + 1


def test_cancel_during_adopt_hands_the_task_to_the_fsm():
    node = FakeNode()
    robot, started = node.robots['robot2'], []
    task = node.tasks.create(['driver'], 'lift_1', [])

    def adopt(r, loc, booking, check):
        task.cancel_event.set()
        check()

    node.mover = SimpleNamespace(dispatch=lambda t, loc, check: (robot, 'b1'), adopt=adopt)
    run_bid(node, task, started.append, lambda note: None)
    assert started == [[robot]]                     # FSM 이 취소 처리 (충전소 복귀 · 재고 되돌림)


def test_own_fallback_keeps_required_hardware():
    node, started = FakeNode(), []
    node.robots['robot1'].hardware, node.robots['robot2'].hardware = 'suction', 'gripper'
    node.mover = SimpleNamespace(dispatch=lambda t, loc, check: None)
    run_bid(node, node.tasks.create(['driver'], 'lift_1', []), started.append, lambda note: None)
    assert [r.id for r in started[0]] == ['robot2']


def test_only_suction_idle_means_no_bid_for_gripper_item(tmp_path):
    node, io = make_bid(tmp_path)
    node.robots['robot1'].hardware, node.robots['robot2'].hardware = 'gripper', 'suction'
    node.robots['robot1'].task_id = 'T999'                                  # 유휴는 흡착 로봇뿐
    assert node.mover.eligible('gripper') == []
    assert node.mover.dispatch(task_for(node), 'tool_rack', lambda: None) is False
    assert not io.sent and not rows(node) and not node.reservations.transit


def test_gripper_item_offers_only_the_idle_gripper_robot(tmp_path):
    node, io = make_bid(tmp_path)
    node.robots['robot1'].hardware, node.robots['robot2'].hardware = 'suction', 'gripper'
    robot, _ = node.mover.dispatch(task_for(node), 'tool_rack', lambda: None)
    assert robot.id == 'robot2' and io.eligible[-1] == ['robot2']
    assert node.mover.bid['requires'] is None                               # 입찰 뒤에는 조건 해제


def test_wrong_hardware_assignment_is_canceled(tmp_path):
    node, io = make_bid(tmp_path)
    node.robots['robot1'].hardware, node.robots['robot2'].hardware = 'suction', 'gripper'
    io.choose = lambda: 'robot1'                                            # adapter 반영이 늦은 경우
    assert node.mover.dispatch(task_for(node), 'tool_rack', lambda: None) is None
    assert io.state['compose.dispatch-1'] == 'canceled' and not node.reservations.transit


def test_run_bid_without_eligible_robot_rejects_like_own():
    node, started, failed = FakeNode(), [], []
    for r in node.robots.values():
        r.hardware = 'suction'
    node.mover = SimpleNamespace(dispatch=lambda t, loc, check: False)
    before = node.inventory.items['driver']['count']
    run_bid(node, node.tasks.create(['driver'], 'lift_1', []), started.append, failed.append)
    assert not started and len(failed) == 1                                 # 기다리지 않고 거절
    assert node.inventory.items['driver']['count'] == before + 1


def test_cleanup_bid_uses_task_type_requirement_gripper_only(tmp_path):
    """작업유형(CLEANUP=cleanup_requires) 기준 입찰 · suction 로봇은 입찰 참가자에 없다."""
    node, io = make_bid(tmp_path)
    task = node.tasks.create([], 'lift_1', [])
    task.bid_requires = 'gripper'
    got = node.mover.dispatch(task, 'lift_1_tray', lambda: None)
    assert got and got[0].hardware == 'gripper'
    assert io.eligible and all(node.robots[r].hardware == 'gripper' for r in io.eligible[-1])
    assert 'robot3' not in io.eligible[-1]
