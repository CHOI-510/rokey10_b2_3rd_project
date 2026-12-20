"""관제 설정(repair_common/config)과 Isaac 설정(isaacpjt sim_config.yaml)의 품목 · 장소 ID 일치 + 운영 품목 정의 검사."""
from pathlib import Path

import yaml
from repair_common.config_loader import ConfigLoader, RobotRegistry

ROOT = Path(__file__).resolve().parents[2]
COMMON = ROOT / 'repair_common/config'
SIM = ROOT / 'isaacpjt/repair_shop/sim_config.yaml'


def _y(path):
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def test_sim_config_ids_match_control_config():
    locs, sim = _y(COMMON / 'locations.yaml'), _y(COMMON / 'manipulation/skills.yaml')
    robots = _y(COMMON / 'robots.yaml')['robots']
    assert set(sim.get('items', {})) <= set(locs['items']), '관제에 없는 Isaac 품목'
    for spec in RobotRegistry(ConfigLoader(COMMON)).simulation_instances():
        cfg = robots[spec['name']]
        assert spec['hardware'] == cfg['hardware']
        home = locs['locations'][cfg['home']]
        assert (round(spec['spawn'][0], 2), round(spec['spawn'][1], 2)) == (round(home['x'], 2), round(home['y'], 2))
    for target in sim.get('place_targets', {}):
        presets = {i.get('place_preset') for i in locs['items'].values()} | {i.get('return_preset') for i in locs['items'].values()}
        assert target in presets, f'관제 어디서도 쓰지 않는 놓기 자세: {target}'


def test_operating_items_are_consistent():
    locs = _y(COMMON / 'locations.yaml')
    places = set(locs['locations'])
    inv = _y(COMMON / 'inventory.yaml')
    for name in ('toolbox_A', 'toolbox_B', 'bulb_box', 'engine_oil', 'washer_fluid', 'stock_box_s', 'stock_box_l', 'front_bumper'):
        item = locs['items'][name]
        assert item['supply_skill']
        if name in ('toolbox_A', 'toolbox_B'):
            assert item['cleanup_requires'] == 'gripper' and item['cleanup_to'] == 'tool_rack'
        else:
            assert item.get('cleanup_policy') == 'worker_disposed' and 'cleanup_to' not in item
        assert item['pick_from'] in places and name in inv['demo']
    assert locs['items']['stock_box_s']['requires'] == 'suction'
    assert {i['requires'] for n, i in locs['items'].items() if n.startswith(('toolbox', 'bulb', 'engine', 'washer'))} == {'gripper'}
    for k in ('driver', 'wrench', 'socket_wrench', 'part_A'):      # 폐기 품목: 정의만 보존, 운영 재고 없음
        assert locs['items'][k]['legacy'] and k not in inv['inventory']
    assert all(d.get('wait') in places for n, d in locs['locations'].items() if d.get('wait'))
    assert {n for n, d in locs['locations'].items() if d.get('status') == 'provisional'} >= {'retail_shelf_wait', 'refuge_west', 'lift_1_bonnet'}
    assert _y(COMMON / 'robots.yaml')['active'] == ['robot1', 'robot2', 'robot3']
