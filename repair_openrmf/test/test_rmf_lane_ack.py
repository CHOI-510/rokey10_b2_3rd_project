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


# ── rmf_backend: 스냅샷 발행 · ack 동기
def test_rmf_io_zone_seq_and_ack():
    import json
    import threading
    from types import SimpleNamespace
    from repair_openrmf import rmf_backend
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
    from repair_openrmf import rmf_backend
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
