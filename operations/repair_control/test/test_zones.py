"""장비 동선 구역 — 로봇이 있으면 차량 명령 거절 · 움직이는 동안 로봇은 그 장소 대기 (ROS 없이)."""
import threading

from fakes import _Log, wait_until
from repair_interfaces.msg import BayState, EquipmentState
from test_equipment import BAYS, FakeClient, FakeTasks, legacy_equipment_config

from repair_common.config_loader import load_locations
from repair_control.equipment import EquipmentManager
from repair_control.reservations import Reservations

LOCS = load_locations()


class Robot:
    def __init__(self, rid, location, xy=(-15.0, -8.0)):
        self.id, self.label, self.location = rid, rid[-1], location
        self.x, self.y = xy


class Node:
    def __init__(self, robots):
        self.estop = False
        self.events = _Log()
        self.tasks = FakeTasks()
        self.robots = {r.id: r for r in robots}
        self.reservations = Reservations(LOCS.get('zones'))
        for r in robots:
            self.reservations.try_acquire(r.location, r.id)


def make(robots, hold=()):
    node = Node(robots)
    made = {}

    def factory(eid):
        made[eid] = FakeClient(hold=eid in hold)
        return made[eid]
    m = EquipmentManager(node, legacy_equipment_config(), factory, BAYS)
    m.items['car_1'].position, m.items['car_2'].position = 'parking_1', 'parking_2'
    return m, made, node


def test_robot_at_tray_blocks_vehicle_enter_with_its_name():
    m, c, _ = make([Robot('robot1', 'charge_A'), Robot('robot2', 'lift_1_tray', (2.8, 2.6))])
    ok, msg = m.command('car_1', 'enter', 'lift_1')
    assert not ok and 'robot2' in msg and '입고' in msg and '옮긴' in msg
    assert 'robot1' not in msg
    assert c['car_1'].calls == []
    assert m.command('car_1', 'enter', 'lift_2')[0]                  # 다른 정비구역 동선은 비어 있음


def test_robot_inside_rect_or_heading_there_blocks():
    m, _, node = make([Robot('robot1', 'lift_1_wait', (2.0, 2.5))])   # 장소는 밖인데 몸은 동선 안 (지나가는 중)
    assert not m.command('car_1', 'enter', 'lift_1')[0]
    m2, _, node2 = make([Robot('robot1', 'charge_A')])
    node2.reservations.try_acquire('bumper_rack_park_1', 'robot1')  # 진입로 안 자리로 가는 중 (예약)
    ok, msg = m2.command('car_1', 'enter', 'lift_1')
    assert not ok and '가는 중' in msg


def test_route_locked_while_moving_robots_wait_then_released():
    m, c, node = make([Robot('robot1', 'charge_A')], hold=('car_1',))
    assert m.command('car_1', 'enter', 'lift_1')[0]
    res = node.reservations
    assert not res.try_acquire('lift_1_tray', 'robot1')               # 잠긴 동안 예약 불가 → wait 지점 대기
    assert 'car_1' in res.blocker('lift_1_tray')
    assert res.blocked_places().get('bumper_rack_park_1') == 'car_1'
    assert res.try_acquire('lift_1_wait', 'robot1')                   # wait 지점은 구역 밖
    ok, msg = m.command('car_2', 'enter', 'lift_2')                   # 출입구 공유 → 차 2 는 기다려야
    assert not ok and '차량 출입구' in msg
    c['car_1'].release()
    assert wait_until(lambda: m.items['car_1'].state == EquipmentState.IDLE)
    assert res.zone_snapshot() == {} and res.try_acquire('lift_1_tray', 'robot1')
    assert m.items['car_1'].position == 'lift_1'


def test_exit_uses_current_lift_route():
    m, _, _ = make([Robot('robot1', 'lift_2_wait', (12.33, 2.6))])
    m.items['car_1'].position = 'lift_1'
    assert m.command('car_1', 'exit', 'parking_1')[0]                 # 리프트 1 동선 → 리프트 2 쪽 로봇은 무관


def failed(m, eid='car_1'):
    return lambda: m.items[eid].state == EquipmentState.FAILED


def test_stopped_car_keeps_route_locked_until_position_is_confirmed():
    """정지 · 실패한 차는 길에 서 있을 수 있다 → 자동으로 풀지 않는다 (예전에는 실패해도 바로 풀렸다)."""
    m, c, node = make([Robot('robot1', 'charge_A')], hold=('car_1',))
    res = node.reservations
    assert m.command('car_1', 'enter', 'lift_1')[0]
    locked = res.zone_snapshot()
    assert m.command('car_1', 'stop')[0] and wait_until(failed(m))
    assert res.zone_snapshot() == locked and not res.try_acquire('lift_1_tray', 'robot1')
    assert '위치 확인' in m.items['car_1'].to_msg().message
    assert not m.command('car_2', 'enter', 'lift_2')[0]                # 출입구를 막고 있을 수 있음
    ok, msg = m.command('lift_1', 'raise')
    assert not ok and '위치 확인' in msg                                # 리프트에 걸쳐 있을 수 있음
    assert not m.command('car_1', 'confirm', 'parking_2')[0]           # 다른 차가 있는 자리
    assert res.zone_snapshot() == locked
    assert m.command('car_1', 'confirm', 'parking_1')[0]
    assert res.zone_snapshot() == {} and m.items['car_1'].position == 'parking_1'
    assert m.items['car_1'].state == EquipmentState.IDLE and len(c['car_1'].calls) == 1   # 장비로는 안 보냄
    assert m.command('lift_1', 'raise')[0]


def test_confirm_needs_a_held_car_and_estop_released():
    m, _, node = make([Robot('robot1', 'charge_A')], hold=('car_1',))
    assert not m.command('car_1', 'confirm', 'parking_1')[0]           # 멈춘 차 없음
    assert m.command('car_1', 'enter', 'lift_1')[0]
    assert not m.command('car_1', 'confirm', 'parking_1')[0]           # 움직이는 중
    node.estop = True
    m.estop()
    assert wait_until(failed(m)) and node.reservations.zone_snapshot()
    assert not m.command('car_1', 'confirm', 'parking_1')[0]
    node.estop = False
    assert m.command('car_1', 'confirm', 'lift_1')[0] and m.items['car_1'].position == 'lift_1'


def test_retry_success_releases_and_retry_failure_keeps_lock():
    m, c, node = make([Robot('robot1', 'charge_A')])
    c['car_1'].ok = False
    for _ in range(2):
        assert m.command('car_1', 'enter', 'lift_1')[0] and wait_until(failed(m))
        assert node.reservations.zone_snapshot()
    c['car_1'].ok = True
    assert m.command('car_1', 'enter', 'lift_1')[0]
    assert wait_until(lambda: m.items['car_1'].state == EquipmentState.IDLE)
    assert node.reservations.zone_snapshot() == {} and not m.items['car_1'].held


def test_command_rejected_before_driving_does_not_hold():
    m, c, node = make([Robot('robot1', 'charge_A')])
    c['car_1'].send = lambda *a: (False, '/car_1/equipment_task goal 거절')
    assert m.command('car_1', 'enter', 'lift_1')[0] and wait_until(failed(m))
    assert node.reservations.zone_snapshot() == {} and not m.items['car_1'].held


def test_stopped_car_is_not_a_parked_car_until_confirmed():
    """정지 → 잠금 유지 → 입고 판정 차단 → 다른 리프트 명령 거절 → 위치 확인 → 해제."""
    m, c, node = make([Robot('robot1', 'charge_A')], hold=('car_1',))
    res, car = node.reservations, m.items['car_1']

    def bays():
        return {b.workplace: b for b in m.bay_msgs()}
    assert m.command('car_1', 'enter', 'lift_1')[0]
    locked = res.zone_snapshot()
    assert m.command('car_1', 'stop')[0] and wait_until(failed(m))
    assert car.held and res.zone_snapshot() == locked
    assert m.bay_vehicle('lift_1') == ''                               # require_vehicle 작업을 받지 않는다
    assert bays()['lift_1'].state == BayState.MOVING and bays()['lift_1'].vehicle_id == 'car_1'
    ok, msg = m.command('car_1', 'enter', 'lift_2')                    # 다른 리프트로 재입고
    assert not ok and '위치 확인' in msg
    assert car.held and car.target == 'lift_1' and res.zone_snapshot() == locked
    assert not m.command('lift_1', 'raise')[0]                         # 리프트 1 보호 유지
    assert m.bay_vehicle('lift_2') == '' and len(c['car_1'].calls) == 1
    assert m.command('car_1', 'confirm', 'lift_1')[0]
    assert res.zone_snapshot() == {} and m.bay_vehicle('lift_1') == 'car_1'
    assert bays()['lift_1'].state == BayState.PARKED


def test_car_stopped_while_leaving_is_not_parked_and_keeps_its_exit():
    m, _, node = make([Robot('robot1', 'charge_A')], hold=('car_1',))
    m.items['car_1'].position = 'lift_1'
    assert m.bay_vehicle('lift_1') == 'car_1'
    m.items['car_2'].position = 'lift_2'                               # parking_2 를 비워 자리 때문의 거절과 구분
    assert m.command('car_1', 'exit', 'parking_1')[0]
    assert m.command('car_1', 'stop')[0] and wait_until(failed(m))
    assert m.bay_vehicle('lift_1') == '' and node.reservations.zone_snapshot()
    ok, msg = m.command('car_1', 'exit', 'parking_2')
    assert not ok and '위치 확인' in msg and not m.command('lift_1', 'raise')[0]
    assert m.command('car_1', 'confirm', 'parking_1')[0]
    assert m.bay_vehicle('lift_1') == '' and m.command('lift_1', 'raise')[0]


def test_lift_has_no_route():
    m, _, _ = make([Robot('robot1', 'charge_A')])
    assert m.route_zones(m.items['lift_1'], 'raise', '') == []


def test_concurrent_lock_and_acquire_never_overlap():
    """구역 잠금과 로봇 예약이 동시에 와도 둘 다 성공하는 일은 없다."""
    for _ in range(200):
        res = Reservations(LOCS.get('zones'))
        r = Robot('robot1', 'charge_A')
        out = {}
        a = threading.Thread(target=lambda: out.__setitem__('car', res.lock_zones(['lane_lift_1'], 'car_1', [r])[0]))
        b = threading.Thread(target=lambda: out.__setitem__('rob', res.try_acquire('lift_1_tray', 'robot1')))
        a.start(); b.start(); a.join(); b.join()
        assert not (out['car'] and out['rob'])
