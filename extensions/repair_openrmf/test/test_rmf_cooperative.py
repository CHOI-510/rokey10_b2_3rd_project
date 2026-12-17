from repair_openrmf.config import load_policy
"""L3-C: 협동 운반 ↔ RMF (RMF 집결 → 정지 확인 → 구역 잠금 · lane 닫힘 → 실행기 → 위치 재동기화) · ROS 없이."""
import sys
import threading
import types
from types import SimpleNamespace

import pytest
from fakes import FakeNode

from repair_common.config_loader import _load as load_config, load_locations, location_xyyaw
from repair_openrmf import rmf_backend
from repair_control.reservations import Reservations

ZONES = load_locations()['zones']
STAGES = ('coop_stage_leader', 'coop_stage_follower')


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    monkeypatch.setattr(rmf_backend, 'STILL_SEC', 0.02)
    monkeypatch.setattr(rmf_backend, 'STOP_CONFIRM_SEC', 0.2)
    monkeypatch.setattr(rmf_backend, 'POLL', 0.005)


class Io:
    """한 로봇씩 쓰는 가짜 RMF Io: 지정한 pose 에 멈춰 있다."""
    def __init__(self, xy=None):
        self.xy = xy

    def action_active(self, rid):
        return False

    def pose(self, rid):
        return self.xy


def backend(io=None, allowed=None):
    node = FakeNode()
    node.reservations = Reservations(ZONES)
    b = rmf_backend.RmfBackend(node, io=io or Io())
    b.allowed_waypoints = set(allowed if allowed is not None else node.locs['locations'])
    return node, b


# ── 설정
def test_policy_stages_and_route_zones():
    _, b = backend()
    assert b.cooperative is None                                   # 기본 꺼짐
    b.enable_cooperative(load_policy())
    assert {k: b.cooperative[k] for k in ('stages', 'route_zones')} == {'stages': STAGES, 'route_zones': []}
    assert set(b.cooperative['tasks']) == {'BUMPER_SUPPLY', 'BUMPER_DISPOSE', 'ASSIST'}    # 작업별 stage (ASSIST 포함)
    assert 'ASSIST' in b.cooperative['allow']
    _, b = backend()
    b.enable_cooperative({'cooperative': {'stages': dict(zip(('leader', 'follower'), STAGES)),
                                          'route_zones': ['lane_lift_1']}})
    assert b.cooperative['route_zones'] == ['lane_lift_1']


@pytest.mark.parametrize('cfg, allowed', [
    ({'stages': {'leader': 'coop_stage_leader', 'follower': 'coop_stage_follower'}}, ['coop_stage_leader']),
    ({'stages': {'leader': 'coop_stage_leader', 'follower': 'coop_stage_leader'}}, None),
    ({'stages': {'leader': 'coop_stage_leader', 'follower': 'coop_stage_follower'}, 'route_zones': ['coop_route']}, None),
    ({}, None),
])
def test_policy_errors_leave_cooperative_off(cfg, allowed):
    _, b = backend(allowed=allowed)
    with pytest.raises(ValueError):
        b.enable_cooperative({'cooperative': cfg})
    assert b.cooperative is None


def test_graph_allows_coop_stages(tmp_path):
    from pathlib import Path
    from repair_openrmf.rmf_graph import generate
    root = Path(__file__).resolve().parents[3]
    report = generate(root / 'repair_common/config', root / 'robotics/repair_navigation/maps/shop_collision.yaml',
                      root / 'robotics/repair_navigation/params/nav2_params.yaml', tmp_path)
    assert set(STAGES) <= set(report['live_allowlist'])
    stage = load_locations()['locations']['coop_stage_leader']
    assert (stage['x'], stage['y']) == (-8.49, 0.9)             # 거치대와의 관계는 repair_common/test/test_assets.py


# ── reservations: 협동 구역 잠금 → lane closure 알림
def test_transport_zones_publish_snapshot_and_route_zones():
    res = Reservations(ZONES)
    sent = []
    res.on_zones_changed = sent.append
    pair = [SimpleNamespace(id='robot1', home='charge_A', location='coop_stage_leader'),
            SimpleNamespace(id='robot2', home='charge_B', location='coop_stage_follower')]
    assert res.acquire_transport('T1', 'stock', 'lift_1_tray', pair, pair, ['lane_lift_2', 'no_such_zone'])
    assert sent == [{'lane_lift_1': 'T1', 'lane_lift_2': 'T1'}]
    res.release_transport('T1', pair)
    res.release_transport('T1', pair)                              # 이미 풀림 → 다시 보내지 않는다
    assert sent[-1] == {} and len(sent) == 2


def test_transport_without_zones_sends_nothing():
    res = Reservations(ZONES)
    sent = []
    res.on_zones_changed = sent.append
    pair = [SimpleNamespace(id='robot1', home='charge_A', location='charge_A'),
            SimpleNamespace(id='robot2', home='charge_B', location='charge_B')]
    assert res.acquire_transport('T1', 'stock', 'stock_wait', pair, pair)
    res.release_transport('T1', pair, returned_home=True)
    assert sent == []


# ── backend: 집결 · lane 대기 · 위치 재동기화
def test_gather_sends_both_robots_concurrently():
    node, b = backend()
    b.cooperative = {'stages': STAGES, 'route_zones': []}
    calls, started = [], threading.Barrier(2, timeout=2)

    def go(robot, loc, check):
        calls.append((robot.id, loc))
        started.wait()                                             # 둘 다 동시에 출발해야 통과
        return True

    b.go = go
    pair = [node.robots['robot1'], node.robots['robot2']]
    assert b.gather(pair, lambda: None) == (True, '')
    assert sorted(calls) == [('robot1', STAGES[0]), ('robot2', STAGES[1])]


def test_gather_reports_failed_and_canceled_robot():
    node, b = backend()
    b.cooperative = {'stages': STAGES, 'route_zones': []}

    def go(robot, loc, check):
        if robot.id == 'robot2':
            raise RuntimeError('취소 또는 비상정지')
        return False

    b.go = go
    ok, why = b.gather([node.robots['robot1'], node.robots['robot2']], lambda: None)
    assert not ok and why == 'robot1, robot2 취소 또는 비상정지'


def test_wait_lanes_closed():
    node, b = backend()
    node.reservations.lanes_synced = lambda: True
    assert b.wait_lanes_closed(0.05)
    node.reservations.lanes_synced = lambda: False
    assert not b.wait_lanes_closed(0.05)


def test_resync_external_matches_nearest_place_or_holds():
    locs = load_locations()
    node, b = backend(Io(location_xyyaw(locs, 'charge_A')[:2]))
    robot = node.robots['robot1']
    assert b.resync_external(robot) == 'charge_A'
    b.io.xy = (location_xyyaw(locs, 'coop_stage_leader')[0] + 0.1, location_xyyaw(locs, 'coop_stage_leader')[1])
    assert b.resync_external(robot) == 'coop_stage_leader'
    assert not node.reservations.transit
    b.io.xy = (0.5, 0.5)                                           # 어느 장소와도 멀다
    assert b.resync_external(robot) == '' and 'robot1:coop' in node.reservations.transit
    assert not node.reservations.start_transit('robot2')           # 위치 모름 → 새 RMF 이동 보류


# ── CooperativeRunner: 순서 (ROS 메시지 · action client 는 가짜)
def _runner_module(monkeypatch):
    action = sys.modules.setdefault('repair_interfaces.action', types.ModuleType('repair_interfaces.action'))
    if not hasattr(action, 'CooperativeTransport'):
        feedback = type('Feedback', (), dict(GATHERING=1, TRANSPORTING=2, SEATING=3, RETREATING=4,
                                             RETURNING=5, STOPPING=6))
        monkeypatch.setattr(action, 'CooperativeTransport', SimpleNamespace(
            Feedback=feedback, Goal=lambda **kw: SimpleNamespace(**kw)), raising=False)
    try:
        import action_msgs.msg  # noqa: F401
    except ImportError:
        monkeypatch.setitem(sys.modules, 'action_msgs', types.ModuleType('action_msgs'))
        monkeypatch.setitem(sys.modules, 'action_msgs.msg', types.ModuleType('action_msgs.msg'))
        sys.modules['action_msgs.msg'].GoalStatus = SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5,
                                                                    STATUS_ABORTED=6)
    sys.modules.pop('repair_control.cooperative_transport', None)
    from repair_control import cooperative_transport
    monkeypatch.setattr(cooperative_transport, 'rclpy', SimpleNamespace(ok=lambda: True))
    return cooperative_transport


class Done:
    def __init__(self, value):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class Client:
    def __init__(self, log, response):
        self.log, self.response, self.goals = log, response, []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.log.append('goal')
        self.goals.append(goal)
        return Done(SimpleNamespace(accepted=True, get_result_async=lambda: Done(self.response),
                                    cancel_goal_async=lambda: None))


class Robot:
    def __init__(self, rid, home):
        self.id, self.home, self.location, self.task_id, self.state = rid, home, home, 'T1', None

    def set_idle_after_transport(self, idle):
        self.state = idle


def make_runner(monkeypatch, *, gather=(True, ''), lanes=True, places=('charge_A', 'charge_B'), returned_home=True):
    module = _runner_module(monkeypatch)
    from repair_interfaces.msg import TaskState
    log, finished = [], []
    pair = [Robot('robot1', 'charge_A'), Robot('robot2', 'charge_B')]
    res = Reservations(ZONES)
    for r in pair:
        res.try_acquire(r.home, r.id)
    res.on_zones_changed = lambda snap: log.append(('zones', dict(snap)))
    status = module.GoalStatus.STATUS_SUCCEEDED
    response = SimpleNamespace(status=status, result=SimpleNamespace(
        success=True, message='완료', leader_stopped=True, follower_stopped=True,
        returned_home=returned_home, stock_at_pickup=False))
    mover = SimpleNamespace(
        cooperative={'stages': STAGES, 'route_zones': ['lane_lift_2']},
        gather=lambda p, check: (log.append('gather'), gather)[1],
        wait_lanes_closed=lambda: (log.append('lanes'), lanes)[1],
        resync_external=lambda r: (log.append(('resync', r.id)), dict(zip(('robot1', 'robot2'), places))[r.id])[1])
    put = []
    node = SimpleNamespace(
        lock=threading.RLock(), estop=False, mover=mover, reservations=res,
        robots={r.id: r for r in pair}, cooperative_client=Client(log, response),
        cooperative_timeout=5.0, cooperative_stop_timeout=1.0,
        events=SimpleNamespace(info=lambda *a, **k: None, warn=lambda m, **k: log.append(('warn', m)),
                               error=lambda m, **k: log.append(('error', m))),
        db=SimpleNamespace(finish_task=lambda t, state, note, stock=None: finished.append((state, note))),
        inventory=SimpleNamespace(put=lambda item, persist=None: (put.append(item), persist({}))))
    task = SimpleNamespace(id='T1', state=None, step='', cancel_event=threading.Event(), finished=lambda: False)
    runner = module.CooperativeRunner(node, task, pair, 'stock', 'lift_1_tray')
    assert runner.rmf is mover
    return runner, task, node, log, finished, put, TaskState


def test_runner_order_gather_lock_lanes_goal_resync(monkeypatch):
    runner, task, node, log, finished, put, TaskState = make_runner(monkeypatch)
    runner.run()
    assert log[:4] == ['gather', ('zones', {'lane_lift_1': 'T1', 'lane_lift_2': 'T1'}), 'lanes', 'goal']
    assert log[4:] == [('resync', 'robot1'), ('resync', 'robot2'), ('zones', {})]
    assert task.state == TaskState.SUCCESS and not put
    goal = node.cooperative_client.goals[0]                         # 실행기 Action 은 그대로
    assert (goal.leader_id, goal.follower_id, goal.pickup_location, goal.receiving_location) == (
        'robot1', 'robot2', 'stock', 'lift_1_tray')
    assert node.reservations.snapshot() == {'charge_A': 'robot1', 'charge_B': 'robot2'}
    assert [r.location for r in node.robots.values()] == ['charge_A', 'charge_B']


def test_runner_gather_failure_never_calls_executor(monkeypatch):
    runner, task, node, log, finished, put, TaskState = make_runner(monkeypatch, gather=(False, 'robot2'))
    runner.run()
    assert log[0] == 'gather' and 'goal' not in log and not any(e[0] == 'zones' for e in log[1:])
    assert task.state == TaskState.FAILED and 'RMF 집결 실패' in task.step
    assert put == ['front_bumper'] and node.reservations.zone_snapshot() == {}


def test_runner_lane_ack_failure_unlocks_and_never_calls_executor(monkeypatch):
    runner, task, node, log, finished, put, TaskState = make_runner(monkeypatch, lanes=False)
    runner.run()
    assert 'goal' not in log and ('zones', {}) in log
    assert task.state == TaskState.FAILED and 'lane' in task.step and put == ['front_bumper']


def test_runner_trusts_resync_over_executor_report(monkeypatch):
    runner, task, node, log, finished, put, TaskState = make_runner(
        monkeypatch, places=('coop_stage_leader', ''))
    runner.run()
    assert any(e[0] == 'warn' and '실제 위치' in e[1] for e in log if isinstance(e, tuple))
    r1, r2 = node.robots.values()
    assert (r1.location, r2.location) == ('coop_stage_leader', '')
    # 확인된 로봇은 실제 자리만 예약 · 위치 모르는 로봇은 예약을 그대로 둔다 (resync 가 RMF 이동을 보류)
    assert node.reservations.snapshot() == {'coop_stage_leader': 'robot1', 'charge_B': 'robot2'}
