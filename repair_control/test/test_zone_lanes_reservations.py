"""L3-A: 장비 구역 잠금 ↔ RMF lane closure 스위치 (reservations 쪽 · ROS 없이)."""
from repair_common.config_loader import load_locations
from repair_control.reservations import Reservations

ZONES = load_locations()['zones']


class Robot:
    def __init__(self, rid, xy, location='charge_A'):
        self.id, self.label, self.location = rid, rid[-1], location
        self.x, self.y = xy


def make(synced=True):
    res = Reservations(ZONES)
    res.zone_lanes = True
    state = {'synced': synced, 'sent': []}
    res.lanes_synced = lambda: state['synced']
    res.on_zones_changed = state['sent'].append
    return res, state


FAR = (-14.5, 0.0)       # 서쪽 corridor · lane_lift_1 rect [1.0, 3.5, 4.8, 8.0] 와 멀다
NEAR = (2.69, 2.4)       # t_lift_1_entry · rect 아래 1.1 m (margin 1.5 m 안)


def test_off_keeps_pr55_behaviour():
    res = Reservations(ZONES)
    assert res.lock_zones(['lane_lift_1'], 'car_1', [])[0]
    assert not res.start_transit('robot2')                       # 잠긴 구역 하나로 모든 RMF 이동 보류
    res.unlock_zones('car_1')
    assert res.start_transit('robot2')
    ok, why = res.lock_zones(['lane_lift_1'], 'car_1', [Robot('robot2', FAR)])
    assert not ok and 'RMF 이동 중' in why                        # 이동 중 로봇이 있으면 거절


def test_on_other_robots_keep_moving_after_ack():
    res, state = make()
    ok, _ = res.lock_zones(['lane_lift_1'], 'car_1', [])
    assert ok and state['sent'][-1] == {'lane_lift_1': 'car_1'}
    assert res.start_transit('robot2')                           # 닫힘 확인됨 → 계속 달린다


def test_on_waits_for_lane_ack():
    res, state = make(synced=False)
    assert res.lock_zones(['lane_lift_1'], 'car_1', [])[0]
    assert not res.start_transit('robot2')                       # ack 전에는 출발 보류
    state['synced'] = True
    assert res.start_transit('robot2')


def test_on_lock_allowed_with_far_moving_robot_refused_near():
    res, _ = make()
    assert res.start_transit('robot2')
    assert res.lock_zones(['lane_lift_1'], 'car_1', [Robot('robot2', FAR)])[0]
    res.unlock_zones('car_1')
    ok, why = res.lock_zones(['lane_lift_1'], 'car_1', [Robot('robot2', NEAR)])
    assert not ok and '구역 근처' in why and 'lane_lift_1' not in res.zone_snapshot()


def test_on_held_transit_blocks_lock_and_new_moves():
    res, _ = make()
    res.hold_transit('robot1')
    ok, why = res.lock_zones(['lane_lift_1'], 'car_1', [Robot('robot1', FAR)])
    assert not ok and '정지 미확인' in why
    assert not res.start_transit('robot2')


def test_on_robot_inside_zone_still_refused():
    res, _ = make()
    ok, why = res.lock_zones(['lane_lift_1'], 'car_1', [Robot('robot1', (2.93, 2.57), 'lift_1_tray')])
    assert not ok and 'lift_1_tray' in why                       # 기존 _robot_in 검사 유지


def test_on_unlock_publishes_empty_snapshot_once():
    res, state = make()
    res.lock_zones(['lane_lift_1'], 'car_1', [])
    res.unlock_zones('car_1')
    res.unlock_zones('car_1')                                    # 이미 풀림 → 다시 보내지 않는다
    assert state['sent'] == [{'lane_lift_1': 'car_1'}, {}]


# ── 장비 명령 순서: 잠금 → lane 닫힘 확인 → 장비 명령
def _equipment(synced):
    from fakes import wait_until
    from repair_interfaces.msg import EquipmentState
    import repair_control.equipment as equipment
    from test_zones import Robot as ZRobot, make as make_equipment
    m, clients, node = make_equipment([ZRobot('robot1', 'charge_A')])
    res = node.reservations
    res.zone_lanes, sent = True, []
    res.on_zones_changed = sent.append
    res.lanes_synced = lambda: synced
    return m, clients, node, sent, wait_until, EquipmentState, equipment


def test_equipment_command_sent_after_lane_ack():
    m, clients, node, sent, wait_until, EquipmentState, _ = _equipment(synced=True)
    assert m.command('car_1', 'enter', 'lift_1')[0]
    assert wait_until(lambda: m.items['car_1'].state == EquipmentState.IDLE)
    assert clients['car_1'].calls == [('enter', 'lift_1')]
    assert sent[0] == {'vehicle_entrance': 'car_1', 'vehicle_route_lift1': 'car_1', 'vehicle_arc_lift1': 'car_1', 'lane_lift_1': 'car_1'} and sent[-1] == {}


def test_equipment_command_not_sent_without_lane_ack(monkeypatch):
    m, clients, node, sent, wait_until, EquipmentState, equipment = _equipment(synced=False)
    monkeypatch.setattr(equipment, 'LANE_ACK_SEC', 0.2)
    assert m.command('car_1', 'enter', 'lift_1')[0]                   # 접수는 됨
    assert wait_until(lambda: m.items['car_1'].state == EquipmentState.FAILED)
    assert clients['car_1'].calls == []                                # 차는 움직이지 않음
    assert 'lane' in m.items['car_1'].message
    assert node.reservations.zone_snapshot() == {} and sent[-1] == {}  # 잠금 해제 · lane 다시 열기 요청


# ── rmf_backend: 스냅샷 발행 · ack 동기
def test_rmf_io_zone_seq_and_ack():
    import json
    import threading
    from types import SimpleNamespace
    from repair_control import rmf_backend
    io = rmf_backend.RmfIo.__new__(rmf_backend.RmfIo)
    out = []
    io._zone_lock, io._zone_sent, io._zone_acked, io._zone_seq = threading.Lock(), 0, 0, 1000
    io._String = lambda data: SimpleNamespace(data=data)
    io._zone_pub = SimpleNamespace(publish=out.append)
    assert not io.lanes_synced()                                   # 아직 아무것도 안 보냄 → 이동 보류
    io.publish_zones({'lane_lift_1': 'car_1'})
    assert json.loads(out[-1].data) == {'seq': 1001, 'zones': {'lane_lift_1': 'car_1'}}
    assert not io.lanes_synced()
    io._on_lane_ack(SimpleNamespace(data=json.dumps({'seq': 1001, 'closed': [48, 49]})))
    assert io.lanes_synced()
    io.publish_zones({})
    assert not io.lanes_synced()                                   # 새 스냅샷은 다시 ack 필요
    io._on_lane_ack(SimpleNamespace(data='not json'))              # 깨진 ack 는 무시
    io._on_lane_ack(SimpleNamespace(data=json.dumps({'seq': 1000})))  # 옛 ack 는 되돌리지 않음
    assert not io.lanes_synced()
    io._on_lane_ack(SimpleNamespace(data=json.dumps({'seq': 1002, 'closed': []})))
    assert io.lanes_synced()


def test_backend_enables_zone_lanes_and_publishes_startup_snapshot():
    from fakes import FakeNode
    from repair_control import rmf_backend
    from test_rmf_backend import Io

    class ZoneIo(Io):
        def __init__(self, locs):
            super().__init__(locs)
            self.published, self.acked = [], False

        def enable_zone_lanes(self):
            pass

        def publish_zones(self, zones):
            self.published.append(dict(zones))

        def lanes_synced(self):
            return self.acked

    node = FakeNode()
    node.reservations = Reservations(ZONES)
    backend = rmf_backend.RmfBackend(node, io=ZoneIo(node.locs))
    backend._enable_zone_lanes()
    res = node.reservations
    assert res.zone_lanes and backend.io.published == [{}]
    assert not res.start_transit('robot1')                           # adapter ack 전
    backend.io.acked = True
    assert res.start_transit('robot1')
    res.end_transit('robot1')
    assert res.lock_zones(['lane_lift_1'], 'car_1', [])[0]
    assert backend.io.published[-1] == {'lane_lift_1': 'car_1'}
