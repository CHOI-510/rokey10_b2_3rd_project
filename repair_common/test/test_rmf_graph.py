from pathlib import Path

import pytest
import yaml

from repair_common.rmf_graph import generate, load


ROOT = Path(__file__).resolve().parents[2]
COMMON = ROOT / 'repair_common/config'
MAP = ROOT / 'repair_navigation/maps/shop.yaml'
NAV = ROOT / 'repair_navigation/params/nav2_params.yaml'


def test_graph_keeps_exact_names_and_excludes_unverified_live_approaches(tmp_path):
    report = generate(COMMON, MAP, NAV, tmp_path)
    graph = load(tmp_path / 'live.graph.yaml')['levels']['L1']
    positions = {meta['name']: (x, y) for x, y, meta in graph['vertices']}
    locs = load(COMMON / 'locations.yaml')['locations']
    assert {name: positions[name] for name in locs} == {
        name: (point['x'], point['y']) for name, point in locs.items()}
    connected = {graph['vertices'][i][2]['name'] for a, b, _ in graph['lanes'] for i in (a, b)}
    assert connected.isdisjoint(report['provisional_wait_park'])
    assert connected.isdisjoint(report['fixed_heading_only'])
    assert len(locs) == 22 and report['fixed_heading_only'] == ['stock', 'waste']
    assert set(report['live_allowlist']) == set(locs) - {'stock', 'waste'}


def test_rejects_shortcut_across_shop_obstacle(tmp_path):
    for source in COMMON.glob('*.yaml'):
        (tmp_path / source.name).write_bytes(source.read_bytes())
    topology_path = tmp_path / 'rmf_topology.yaml'
    topology = load(topology_path)
    topology['links'].append(['stock_wait', 'lift_1_park_1'])
    topology_path.write_text(yaml.safe_dump(topology))
    with pytest.raises(ValueError, match='crosses occupied/unknown'):
        generate(tmp_path, MAP, NAV, tmp_path / 'bad')


def test_l2_fleet_marks_both_common_chargers(tmp_path):
    report = generate(COMMON, MAP, NAV, tmp_path, robot_ids=['robot1', 'robot2'])
    assert report['robots'] == {'robot1': 'charge_A', 'robot2': 'charge_B'}
    fleet = load(tmp_path / 'fleet.yaml')['rmf_fleet']
    assert fleet['robots'] == {rid: {'charger': home} for rid, home in report['robots'].items()}
    vertices = load(tmp_path / 'live.graph.yaml')['levels']['L1']['vertices']
    assert {meta['name'] for _, _, meta in vertices if meta.get('is_charger')} == set(report['robots'].values())


def _lane_names(graph):
    names = [meta['name'] for _, _, meta in graph['vertices']]
    return [(names[a], names[b]) for a, b, _ in graph['lanes']]


def test_zone_lanes_match_graph_lane_indexes(tmp_path):
    report = generate(COMMON, MAP, NAV, tmp_path, robot_ids=['robot1', 'robot2'])
    zones = load(COMMON / 'locations.yaml')['zones']
    for profile in ('live', 'fake'):
        lanes = _lane_names(load(tmp_path / f'{profile}.graph.yaml')['levels']['L1'])
        mapping = load(tmp_path / f'{profile}.zone_lanes.yaml')
        assert mapping and all(mapping.values())
        assert all(0 <= i < len(lanes) for ids in mapping.values() for i in ids)
        for zone, ids in mapping.items():
            hit = {lanes[i] for i in ids}
            assert all((b, a) in hit for a, b in hit)                 # 양방향을 함께 닫는다
            assert sorted(map(sorted, report['zone_lanes'][profile][zone])) == sorted(
                sorted(p) for p in {tuple(sorted(l)) for l in hit})
        assert 'vehicle_entrance' not in mapping or zones['vehicle_entrance'].get('rect')
        assert 'forklift_area' not in mapping                      # rect · places 없음 → 매핑 제외
        lift_1 = {lanes[i] for i in mapping['lane_lift_1']}
        assert ('t_lift_1_dock', 'lift_1_tray') in lift_1
        assert ('t_central', 't_lift_1') not in lift_1 and ('t_lift_1', 't_lift_2') not in lift_1


def test_segment_rect_hit():
    from repair_common.rmf_graph import _segment_hits_rect
    rect = [1.0, 3.5, 4.8, 8.0]
    assert _segment_hits_rect((2.69, 2.4), (2.93, 4.35), rect)        # 밖 → 안
    assert _segment_hits_rect((0.0, 5.0), (6.0, 5.0), rect)           # 관통 (끝점 둘 다 밖)
    assert not _segment_hits_rect((0.0, 0.0), (13.68, 0.0), rect)     # y=0 corridor
    assert not _segment_hits_rect((5.0, 0.0), (5.0, 10.0), rect)      # 옆을 지나감
