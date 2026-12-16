from repair_openrmf.config import load_policy
"""C단계: 협동(범퍼 운반·폐기) · ASSIST · 자동 대피 · 작업별 gather/route_zones (fake IO · ROS 없이)."""
import threading

import pytest
from fakes import FakeNode, wait_until
from repair_interfaces.msg import RobotState, TaskState
from test_rmf_cooperative import Io, backend  # noqa: F401  (fixture 재사용)

from repair_common.config_loader import _load as load_config
from repair_control import ops as ops_module
from repair_control.reservations import Reservations
from repair_database.db import RepairDB

WP = 'lift_1'


def make(profile='fake'):
    node = FakeNode(db=RepairDB(':memory:'), profile=profile)
    node.reservations = Reservations(node.locs['zones'])
    for r in node.robots.values():
        node.reservations.try_acquire(r.home, r.id)
    return node


def finished(node, tid, sec=10):
    return wait_until(lambda: node.tasks.get(tid).finished(), sec)


def place_robot(node, rid, loc, state=RobotState.WAITING):
    r = node.robots[rid]
    r.location, r.state = loc, state
    node.reservations.release_all(rid)
    node.reservations.try_acquire(loc, rid)
    return r


# ── 작업별 gather / route_zones
def test_policy_has_stages_and_route_zones_per_task_and_gather_uses_them():
    node, b = backend()
    b.enable_cooperative(load_policy())
    assert b.stages_for('BUMPER_DISPOSE') == ('bumper_rack_park_1', 'bumper_rack_park_2')
    assert b.stages_for('ASSIST') == ('lift_1_wait', 'lift_2_wait')
    assert b.stages_for(None) == ('coop_stage_leader', 'coop_stage_follower')
    assert b.route_zones_for('BUMPER_DISPOSE', 'lift_2') == ['bumper_route_rack', 'waste_route']
    calls = []
    b.go = lambda robot, loc, check: calls.append((robot.id, loc)) or True
    pair = [node.robots['robot1'], node.robots['robot3']]
    assert b.gather(pair, lambda: None, 'ASSIST') == (True, '')
    assert sorted(calls) == [('robot1', 'lift_1_wait'), ('robot3', 'lift_2_wait')]


# ── 자동 대피
def test_evacuation_moves_waiting_robot_to_refuge_and_restores_it():
    node = make()
    r = place_robot(node, 'robot2', 'bumper_rack_park_1')
    zones = ['lane_lift_1']
    assert node.evac.targets(zones)[0][0] is r
    ok, why = node.evac.clear(zones, 'car_1')
    assert ok, why
    assert r.location.startswith('refuge') and r.state == RobotState.YIELDING and r.yield_req
    assert node.reservations.zones['lane_lift_1']                      # 구역은 아직 안 잠겼다 → 호출자가 잠근다
    ok, _ = node.reservations.lock_zones(zones, 'car_1', node.robots.values())
    assert ok                                                          # 이탈 확인 후라서 잠금 성공
    node.reservations.unlock_zones('car_1')
    node.evac.restore('car_1')
    assert r.location == 'bumper_rack_park_1' and r.state == RobotState.WAITING and not r.yield_req
    assert any('동선 대피' in m for m in node._log.lines)


@pytest.mark.parametrize('setup', ['holding', 'bonnet', 'quarantine', 'manip'])
def test_evacuation_refuses_unsafe_robot_and_names_it(setup):
    node = make()
    r = place_robot(node, 'robot2', 'bumper_rack_park_1')
    if setup == 'holding':
        r.holding = 'bulb_box'
    elif setup == 'bonnet':
        r.holding = 'bonnet'
    elif setup == 'quarantine':
        r.control_override = 'QUARANTINED'
    else:
        r.state = RobotState.PICKING
    ok, why = node.evac.clear(['lane_lift_1'], 'car_1')
    assert not ok and 'robot2' in why
    assert r.location == 'bumper_rack_park_1' and not r.yield_req          # 강제 이동 없음


def test_evacuation_waits_for_running_step_then_pauses_task_thread():
    """작업 중 로봇: 진행 중 단계가 끝난 경계에서 일시정지 → 대피 → 복귀 후 같은 흐름 재개."""
    node = make()
    node.inventory.adjust('bulb_box', 3)
    ok, tid, _, msg = node.ops.command('REQUEST', WP, ['bulb_box'])
    assert ok, msg
    assert finished(node, tid)
    robot = node.sessions.waiting(WP)[0]                              # 공급 후 lift_1 대기 칸에서 대기 중
    ok, why = node.evac.clear(['lane_lift_1'], 'car_1')
    assert ok, why
    assert robot.location.startswith('refuge')
    node.evac.restore('car_1')
    assert robot.location.startswith('bumper_rack_park') and not robot.yield_req and robot.available()


def test_equipment_vehicle_command_evacuates_robots_before_locking(monkeypatch):
    from repair_control.equipment import EquipmentManager
    node = make()
    r = place_robot(node, 'robot2', 'bumper_rack_park_1')

    class Client:
        def __init__(self):
            self.calls = []
        def ready(self): return True
        def begin(self): pass
        def cancel(self): pass
        def send(self, op, target, on_phase):
            self.calls.append((op, target, node.reservations.zone_snapshot().copy(), r.location))
            return True, ''
    clients = {}
    cfg = {'equipment': {'car_1': {'kind': 'vehicle', 'start': 'parking_1',
                                   'ops': {'enter': ['lift_1'], 'exit': ['parking_1']}},
                         'lift_1': {'kind': 'lift', 'ops': {'raise': [], 'lower': []}}},
           'parking': ['parking_1'], 'routes': {'vehicle': {'lift_1': ['lane_lift_1']}}}
    em = EquipmentManager(node, cfg, lambda eid: clients.setdefault(eid, Client()), bays={})
    node.equipment = em
    ok, msg = em.command('car_1', 'enter', 'lift_1')
    assert ok, msg
    assert wait_until(lambda: clients['car_1'].calls and em.items['car_1'].state != 1, 5)
    op, target, zones, where = clients['car_1'].calls[0]
    assert zones == {'lane_lift_1': 'car_1'} and where.startswith('refuge')
    assert wait_until(lambda: r.location == 'bumper_rack_park_1' and not r.yield_req)   # 해제 뒤 원래 자리로
    # 길에 멈추면: 대피한 로봇도 위치 확인 전에는 돌려보내지 않는다
    em.items['car_1'].position = 'parking_1'
    clients['car_1'].send = lambda *x: (False, 'stopped')
    assert em.command('car_1', 'enter', 'lift_1')[0]
    assert wait_until(lambda: em.items['car_1'].held)
    assert r.location.startswith('refuge') and r.yield_req and node.reservations.zone_snapshot()
    em.items['car_1'].ops['confirm'] = ['parking_1']
    assert em.command('car_1', 'confirm', 'parking_1')[0]
    assert wait_until(lambda: r.location == 'bumper_rack_park_1' and not r.yield_req)


def test_equipment_vehicle_command_held_back_when_robot_cannot_evacuate():
    from repair_control.equipment import EquipmentManager
    node = make()
    r = place_robot(node, 'robot2', 'bumper_rack_park_1')
    r.holding = 'bonnet'
    clients = {}

    class Client:
        def ready(self): return True
        def begin(self): pass
        def cancel(self): pass
        def send(self, *a): return True, ''
    cfg = {'equipment': {'car_1': {'kind': 'vehicle', 'start': 'parking_1', 'ops': {'enter': ['lift_1']}},
                         'lift_1': {'kind': 'lift', 'ops': {'raise': [], 'lower': []}}},
           'parking': ['parking_1'], 'routes': {'vehicle': {'lift_1': ['lane_lift_1']}}}
    em = EquipmentManager(node, cfg, lambda eid: clients.setdefault(eid, Client()), bays={})
    ok, msg = em.command('car_1', 'enter', 'lift_1')
    assert not ok and 'robot2' in msg and '대피 불가' in msg


# ── 협동: 범퍼 운반 · 폐기 (CooperativeTransport 재사용 · 실행기는 가짜)
class _Client:
    def server_is_ready(self):
        return True


def coop_node(monkeypatch):
    pytest.importorskip('action_msgs.msg')        # CooperativeRunner 는 ROS 설치가 있을 때만
    node = make()
    node.cooperative_client = _Client()
    started = []
    import repair_control.cooperative_transport as ct
    monkeypatch.setattr(ct.CooperativeRunner, 'start',
                        lambda self: started.append((self.task.id, self.task_type, self.pickup, self.receiving,
                                                     [r.id for r in self.pair], self.reserve)))
    return node, started


def test_bumper_supply_and_dispose_use_cooperative_runner(monkeypatch):
    node, started = coop_node(monkeypatch)
    before = node.inventory.items['front_bumper']['count']
    ok, tid, _, msg = node.ops.command('REQUEST', WP, ['front_bumper'])
    assert ok, msg
    assert started[0][1:4] == ('BUMPER_SUPPLY', 'coop_stage_leader', 'lift_1_tray') and started[0][5]   # 부품 창고 stock 아님
    assert node.inventory.items['front_bumper']['count'] == before - 1
    assert len(set(started[0][4])) == 2 and all(node.robots[r].hardware == 'gripper' for r in started[0][4])
    for rid in started[0][4]:
        node.robots[rid].task_id, node.robots[rid].state = '', RobotState.CHARGING
    node.tasks.get(tid).state = TaskState.SUCCESS
    ok, tid2, _, msg = node.ops.command('CLEANUP', WP, ['front_bumper'])
    assert ok, msg
    assert started[1][1:4] == ('BUMPER_DISPOSE', 'bumper_rack_park_1', 'waste')
    assert node.inventory.items['front_bumper']['count'] == before - 1     # 폐기는 재고 변화 없음


def test_bumper_needs_two_robots_all_or_nothing_queue(monkeypatch):
    node, started = coop_node(monkeypatch)
    node.robots['robot2'].task_id = 'BUSY'                                 # gripper 는 1대만 남음
    ok, tid, _, msg = node.ops.command('REQUEST', WP, ['front_bumper'])
    assert ok and tid in node.ops.queue and not started and '동시' in msg
    assert node.robots['robot1'].task_id == ''                             # 부분 배정 금지
    node.robots['robot2'].task_id = ''
    assert wait_until(lambda: started, 5) and tid not in node.ops.queue


def test_real_profile_rejects_bumper_dispose_unsupported(monkeypatch):
    node, started = coop_node(monkeypatch)
    node.capabilities = type(node.capabilities)(__import__('repair_common.config_loader', fromlist=['x']).load_capabilities(), 'real')
    ok, _, code, _ = node.ops.command('CLEANUP', WP, ['front_bumper'])
    assert not ok and code == 'UNSUPPORTED' and not started


# ── ASSIST
def test_assist_full_sequence_and_release():
    node = make()
    node.inventory.adjust('washer_fluid', 2)
    ok, tid, _, msg = node.ops.command('ASSIST', WP, ['WASHER_REFILL'])
    assert ok, msg
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.SUCCESS, node.tasks.get(tid).step
    g, s = node.robots['robot1'], node.robots['robot3']                  # gripper 최고 배터리 · suction=robot3
    gripper = next(r for r in node.robots.values() if ('manip', 'pour', 'washer_fluid', 'lift_1_pour') in r.log)
    skills = [e[1] for e in s.log if e[0] == 'manip']
    assert skills == ['bonnet_open', 'bonnet_close'] and s.hardware == 'suction'
    assert [e[1] for e in gripper.log if e[0] == 'manip'] == ['shelf_search_pick', 'pour']
    order = [m for m in node._log.lines if '구역' in m]
    assert any('구역 잠금 lane_lift_1' in m for m in order) and any('구역 해제' in m for m in order)
    assert node.reservations.zone_snapshot() == {} and s.holding == '' and s.control_override == ''
    assert gripper.hardware == 'gripper'
    assert node.inventory.items['washer_fluid']['count'] == 1


def test_assist_failure_while_bonnet_open_keeps_suction_and_waits_for_safety():
    node = make()
    node.inventory.adjust('engine_oil', 2)
    node.robots['robot1'].script['pour'] = [('FAILED', [], True)]
    node.robots['robot2'].script['pour'] = [('FAILED', [], True)]
    ok, tid, _, _ = node.ops.command('ASSIST', WP, ['ENGINE_OIL_REFILL'])
    assert ok and finished(node, tid)
    s = node.robots['robot3']
    assert node.tasks.get(tid).state == TaskState.FAILED
    assert s.control_override == 'QUARANTINED' and s.holding == 'bonnet'      # 흡착 해제 없음
    assert 'bonnet_close' not in [e[1] for e in s.log if e[0] == 'manip']
    assert node.reservations.zone_snapshot().get('lane_lift_1') == tid        # 구역 잠금 유지
    node.ops.release_quarantine(s)                                            # 작업자 확인 후 해제
    assert s.control_override == '' and node.reservations.zone_snapshot() == {}


def test_assist_requires_gripper_and_suction_together():
    node = make()
    node.inventory.adjust('washer_fluid', 2)
    node.robots['robot3'].task_id = 'BUSY'                                    # suction 사용 중 → 대기열 (부분 배정 금지)
    ok, tid, _, msg = node.ops.command('ASSIST', WP, ['WASHER_REFILL'])
    assert ok and tid in node.ops.queue
    assert all(r.task_id in ('', 'BUSY') for r in node.robots.values())
    node.tasks.get(tid).cancel_event.set()
    assert finished(node, tid) and node.tasks.get(tid).state == TaskState.CANCELED
    assert node.inventory.items['washer_fluid']['count'] == 2                  # 재고 복구


def test_assist_unsupported_in_real_profile():
    node = make('real')
    ok, _, code, _ = node.ops.command('ASSIST', WP, ['WASHER_REFILL'])
    assert not ok and code == 'UNSUPPORTED'


# ── P0 안전 보완
def test_bumper_pickup_prefers_supply_from():
    from repair_control.ops import bumper_pickup
    assert bumper_pickup({'pick_from': 'stock', 'supply_from': 'bumper_stock'}) == 'bumper_stock'
    assert bumper_pickup({'pick_from': 'stock'}) == 'stock'


def test_bonnet_open_failure_counts_as_holding_and_blocks_summon_until_release():
    node = make()
    node.inventory.adjust('washer_fluid', 2)
    node.robots['robot3'].script['bonnet_open'] = [('FAILED', [], False)]       # 열다가 실패 (반쯤 열림일 수 있음)
    ok, tid, _, _ = node.ops.command('ASSIST', WP, ['WASHER_REFILL'])
    assert ok and finished(node, tid)
    s = node.robots['robot3']
    assert s.holding == 'bonnet' and s.control_override == 'QUARANTINED'
    assert node.reservations.zone_snapshot().get('lane_lift_1') == tid           # 구역 잠금 유지
    assert 'RELEASE' in node.ops.summon_block(s)                                  # 소환으로 끌고 가지 않음
    ok, _, code, msg = node.ops.command('RELEASE', WP, [], ['robot3'])
    assert ok and 'robot3' in msg
    assert s.holding == '' and s.control_override == '' and node.reservations.zone_snapshot() == {}
    assert node.ops.summon_block(s) == ''


def test_bonnet_open_unsupported_is_not_holding():
    node = make()
    node.inventory.adjust('washer_fluid', 2)
    node.robots['robot3'].script['bonnet_open'] = [('UNSUPPORTED', [], True)]
    ok, tid, _, _ = node.ops.command('ASSIST', WP, ['WASHER_REFILL'])
    assert ok and finished(node, tid)
    s = node.robots['robot3']
    assert s.holding == '' and s.control_override == ''


def test_release_needs_robot():
    node = make()
    assert node.ops.command('RELEASE', WP, [], [])[0] is False
