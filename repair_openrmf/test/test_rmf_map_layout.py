"""화면용 지도: 장소·경유점·lane·구역 · 닫힌 lane 이 RMF zone_lane_map 과 같은지."""
from repair_common import map_layout
from repair_openrmf import rmf_graph
from repair_openrmf.config import config_dir
from repair_common.config_loader import _load


def test_layout_has_places_transit_and_valid_edges():
    m = map_layout.build(topology=rmf_graph.load(config_dir() / 'rmf_topology.yaml'))
    locs, topo = _load('locations.yaml'), rmf_graph.load(config_dir() / 'rmf_topology.yaml')
    assert set(locs['locations']) <= set(m['points'])
    assert set(topo['transit']) <= set(m['points'])
    assert m['edges'] and all(a in m['points'] and b in m['points'] for a, b in m['edges'])
    assert m['kind']['charge_A'] == 'charge' and all(m['kind'][t] == 'transit' for t in topo['transit'])
    x0, y0, x1, y1 = m['bounds']
    assert all(x0 <= x <= x1 and y0 <= y <= y1 for x, y in m['points'].values())


def test_zone_edges_match_rmf_lane_closure_rule():
    m = map_layout.build(topology=rmf_graph.load(config_dir() / 'rmf_topology.yaml'))
    locs = _load('locations.yaml')
    _, pairs = rmf_graph.zone_lane_map(locs.get('zones'), m['points'], [tuple(e) for e in m['edges']])
    assert {z: [m['edges'][k] for k in ks] for z, ks in m['zone_edges'].items()} == pairs


def test_closed_edges_from_status_zone_locks():
    m = map_layout.build(topology=rmf_graph.load(config_dir() / 'rmf_topology.yaml'))
    z = next(iter(m['zone_edges']))
    assert map_layout.locked([f'{z}=car_1', 'bad']) == {z: 'car_1', 'bad': ''}
    assert map_layout.closed_edges(m, [f'{z}=car_1']) == set(m['zone_edges'][z])
    assert map_layout.closed_edges(m, []) == set()
