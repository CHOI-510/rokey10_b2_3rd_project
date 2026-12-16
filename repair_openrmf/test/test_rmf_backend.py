"""move_backend:=rmf · PR #19 인터락: 예약 전 요청 없음, 정지 확인 전 예약 해제 없음 (RMF 통신은 가짜)."""
import threading
import time
from types import SimpleNamespace

import pytest
from fakes import FakeNode, wait_until
from repair_interfaces.msg import RobotState

from repair_common.config_loader import load_locations, location_xyyaw
from repair_openrmf import rmf_backend
from repair_control.move_backend import make_backend
from repair_control.reservations import Reservations
from repair_control.summon import TimedSummonRunner as SummonRunner


class Io:
    def __init__(self, locs, outcome='completed'):
        self.locs, self.outcome, self.sent, self.active = locs, outcome, [], False
        self.xy = location_xyyaw(locs, 'charge_A')[:2]
        self.states = {}

    def ready(self):
        return True

    def send(self, payload):
        self.sent.append(payload)
        if payload['type'] == 'robot_task_request':
            wp = payload['request']['description']['phases'][0]['activity']['description']['one_of'][0]['waypoint']
            self.dest = location_xyyaw(self.locs, wp)[:2]
        return str(len(self.sent))

    def response(self, request_id):
        return {'success': True, 'state': {'booking': {'id': 't' + request_id}}}

    def status(self, task_id):
        if self.outcome == 'completed':
            self.xy = self.dest
        return self.states.get(task_id, self.outcome)

    def action_active(self, rid):
        return self.active

    def standard_traffic_ready(self):
        return True

    def pose(self, rid):
        return self.xy

    def cancel_motion(self, rid):
        pass

    def requests(self):
        return [p for p in self.sent if p['type'] == 'robot_task_request']


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    monkeypatch.setattr(rmf_backend, 'STILL_SEC', 0.02)
    monkeypatch.setattr(rmf_backend, 'STOP_CONFIRM_SEC', 0.2)
    monkeypatch.setattr(rmf_backend, 'POLL', 0.005)


def setup(outcome='completed'):
    node = FakeNode()
    node.reservations = Reservations(load_locations().get('zones'))
    node.reservations.try_acquire('charge_A', 'robot1')
    node.mover = rmf_backend.RmfBackend(node, io=Io(node.locs, outcome))
    return node, node.robots['robot1'], node.mover.io


def test_standard_traffic_rejects_duplicate_move_to():
    counts = {'/rmf_traffic/schedule_startup': 1,
              '/robot1/move_to/_action/status': 1, '/robot2/move_to/_action/status': 1}
    io = rmf_backend.RmfIo.__new__(rmf_backend.RmfIo)
    io._node = SimpleNamespace(count_publishers=counts.__getitem__)
    io._cancel = {rid: SimpleNamespace(service_is_ready=lambda: True) for rid in ('robot1', 'robot2')}
    assert io.standard_traffic_ready()
    counts['/robot1/move_to/_action/status'] = 2
    assert not io.standard_traffic_ready()
    counts['/robot1/move_to/_action/status'] = 1
    counts['/rmf_traffic/schedule_startup'] = 0
    assert not io.standard_traffic_ready()


def test_backend_names():
    for name in ('reservations', 'rmf'):
        assert make_backend(name, FakeNode(), {'rmf': rmf_backend.RmfBackend}).name == name


def test_success_releases_previous_place_after_arrival():
    node, robot, io = setup()
    assert node.mover.go(robot, 'stock')
    assert robot.location == 'stock' and node.reservations.snapshot() == {'stock': 'robot1'}
    assert not node.reservations.transit and len(io.requests()) == 1


def test_stale_pose_refusal_includes_clock_domain_diagnostics():
    node, robot, io = setup()
    io.pose = lambda _rid: None
    io.pose_diagnostic = lambda _rid: 'tf_stale sim_age=0.567s wall_since_tf=0.772s'

    assert not node.mover.go(robot, 'stock')
    assert not io.requests()
    assert any('tf_stale sim_age=0.567s wall_since_tf=0.772s' in line
               for line in node.events.lines)


def test_no_request_while_destination_is_locked_by_equipment():
    node, robot, io = setup()
    ok, why = node.reservations.lock_zones(['lane_lift_1'], 'car_1', [])
    assert ok, why
    result = {}
    th = threading.Thread(target=lambda: result.update(ok=node.mover.go(robot, 'lift_1_tray')), daemon=True)
    th.start()
    time.sleep(0.1)
    assert io.requests() == []                       # 목적지 잠김 · wait 지점도 잠긴 동안 RMF 요청 없음
    node.reservations.unlock_zones('car_1')
    th.join(3)
    assert result['ok']


def test_duplicate_move_does_not_reserve_a_second_destination():
    node, robot, io = setup(outcome='underway')
    move = threading.Thread(target=lambda: node.mover.go(robot, 'stock'), daemon=True)
    move.start()
    assert wait_until(io.requests)
    try:
        assert node.mover.go(robot, 'tool_rack') is False
        assert 'tool_rack' not in node.reservations.snapshot()
        assert len(io.requests()) == 1
    finally:
        io.outcome = 'canceled'
        move.join(3)
    assert not move.is_alive()


def test_estop_during_claim_does_not_publish(monkeypatch):
    node, robot, io = setup()
    claim = node.mover._claim

    def claim_then_stop(*args):
        result = claim(*args)
        with node.lock:
            node.estop = True
        return result

    monkeypatch.setattr(node.mover, '_claim', claim_then_stop)
    assert node.mover.go(robot, 'stock') is False
    assert not io.requests()
    assert not node.reservations.transit
    assert node.reservations.snapshot() == {'charge_A': 'robot1', 'stock': 'robot1'}


def test_summon_rejects_publish_after_stop_and_release(monkeypatch):
    node, robot, io = setup()
    node.estop_generation, node.db = 0, None
    final_states = []
    monkeypatch.setattr(robot, 'set_idle_after_transport', final_states.append, raising=False)
    runner = SummonRunner(node, robot, 'stock')
    claim = node.mover._claim

    def claim_after_stop_cycle(*args):
        result = claim(*args)
        with node.lock:
            node.estop_generation += 1
        return result

    monkeypatch.setattr(node.mover, '_claim', claim_after_stop_cycle)
    runner._run()
    assert final_states == [RobotState.FAILED]
    assert not io.requests()
    assert not node.reservations.transit


def test_equipment_cannot_lock_route_while_rmf_is_moving():
    node, robot, io = setup(outcome='underway')
    th = threading.Thread(target=lambda: node.mover.go(robot, 'stock'), daemon=True)
    th.start()
    assert wait_until(lambda: io.requests())
    ok, why = node.reservations.lock_zones(['lane_lift_1'], 'car_1', [])
    assert not ok and 'robot1' in why
    io.outcome, io.states = 'canceled', {}
    th.join(3)


def test_unconfirmed_stop_keeps_reservations_and_blocks_next_move():
    node, robot, io = setup(outcome='failed')
    io.active = False
    orig = io.status
    stop_attempts = []

    def status(task_id):
        outcome = orig(task_id)
        if outcome == 'failed' and not stop_attempts:
            io.active = True  # RMF booking은 종결됐지만 MoveTo는 계속 실행 중이다.
        return outcome

    io.status = status
    io.cancel_motion = stop_attempts.append
    assert node.mover.go(robot, 'stock') is False
    assert stop_attempts == ['robot1']
    assert not any(p['type'] == 'cancel_task_request' for p in io.sent)
    assert node.reservations.snapshot() == {'charge_A': 'robot1', 'stock': 'robot1'}
    assert node.reservations.transit == {'robot1'}
    assert node.mover.go(robot, 'tool_rack') is False and len(io.requests()) == 1
    io.active = False                                  # 실제로 멈춘 뒤에야 다음 이동
    io.outcome = 'completed'
    io.states = {'t1': 'failed'}
    assert node.mover.go(robot, 'tool_rack') and not node.reservations.transit


def test_lost_cancel_ack_and_stale_tf_keep_booking_until_fresh_stationary_pose():
    node, robot, io = setup(outcome='failed')
    original_pose = io.pose
    original_status = io.status
    cancel_requests = []
    io.cancel_motion = lambda rid: cancel_requests.append(rid)  # 응답 유실 재현

    def status_then_tf_stales(task_id):
        status = original_status(task_id)
        io.pose = lambda _rid: None                           # 요청 발행 후 TF stale
        return status

    io.status = status_then_tf_stales

    assert not node.mover.go(robot, 'stock')
    assert cancel_requests == ['robot1']
    assert node.reservations.transit == {'robot1'}
    assert node.reservations.snapshot() == {'charge_A': 'robot1', 'stock': 'robot1'}
    assert node.mover.go(robot, 'tool_rack') is False
    assert len(io.requests()) == 1

    io.pose = original_pose                                  # TF fresh + stationary samples
    io.status = original_status
    io.outcome = 'completed'
    assert node.mover.go(robot, 'tool_rack')
    assert not node.reservations.transit
    assert node.reservations.snapshot() == {'tool_rack': 'robot1'}


def test_cancel_stops_and_raises():
    node, robot, io = setup(outcome='underway')
    stop = threading.Event()

    class Cancel(Exception):
        pass

    orig = io.send

    def send(payload):
        request_id = orig(payload)
        if payload['type'] == 'cancel_task_request':
            io.outcome = 'canceled'
        return request_id

    io.send = send

    def check():
        if stop.is_set():
            raise Cancel()
    threading.Timer(0.05, stop.set).start()
    with pytest.raises(Cancel):
        node.mover.go(robot, 'stock', check)
    assert any(p['type'] == 'cancel_task_request' for p in io.sent)
    assert not node.reservations.transit


def quarantine_by_lost_response():
    node, robot, io = setup(outcome='underway')
    replies = {}
    io.response = replies.get
    assert node.mover.go(robot, 'stock') is False
    assert node.reservations.transit == {'robot1'}
    return node, robot, io, replies


def test_late_acceptance_is_cancelled_and_released_only_after_stop(monkeypatch):
    monkeypatch.setattr(rmf_backend, 'RESPONSE_SEC', 0.05)
    node, robot, io, replies = quarantine_by_lost_response()
    replies['1'] = {'success': True, 'state': {'booking': {'id': 't1'}}}
    io.active = True
    assert node.mover.go(robot, 'tool_rack') is False
    assert node.reservations.transit == {'robot1'} and len(io.requests()) == 1
    assert {'type': 'cancel_task_request', 'task_id': 't1'} in io.sent
    io.active, io.states = False, {'t1': 'canceled'}
    assert node.mover._confirm_stop(robot, node.mover._unconfirmed['robot1'])
    assert not node.reservations.transit and not node.mover._unconfirmed


def test_late_rejection_releases_only_when_still(monkeypatch):
    monkeypatch.setattr(rmf_backend, 'RESPONSE_SEC', 0.05)
    node, robot, io, replies = quarantine_by_lost_response()
    pending = node.mover._unconfirmed['robot1']
    assert not node.mover._confirm_stop(robot, pending)          # 응답 전에는 그대로
    replies['1'] = {'success': False}
    io.moving = lambda rid: True
    assert not node.mover._confirm_stop(robot, pending) and node.reservations.transit
    io.moving = lambda rid: False
    assert node.mover._confirm_stop(robot, pending) and not node.reservations.transit


def test_rotation_in_place_is_not_a_confirmed_stop():
    node, robot, io = setup()
    turns = iter(range(10_000))
    io.pose = lambda rid: (*io.xy, next(turns) * 0.1)
    assert node.mover._still('robot1') is None


def test_two_robots_move_together_and_an_unconfirmed_one_holds_new_moves():
    res = Reservations(load_locations().get('zones'))
    assert res.start_transit('robot1') and res.start_transit('robot2')
    res.hold_transit('robot1')
    res.end_transit('robot2')
    assert not res.start_transit('robot2')
    res.end_transit('robot1')
    assert res.start_transit('robot2')
