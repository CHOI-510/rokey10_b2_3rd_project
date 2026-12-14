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
    assert set(report['live_allowlist']) == {
        'charge_A', 'charge_B', 'charge_C', 'charge_D', 'stock_wait', 'waste_wait',
        'lift_1_wait', 'lift_1_park_1', 'lift_1_park_2',
        'lift_2_wait', 'lift_2_park_1', 'lift_2_park_2',
    }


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
