"""에셋과 배치 좌표는 한 곳에만 적는다 (Isaac · ROS · USD 라이브러리 없이 확인할 수 있는 규칙).
실제 크기 · 장면 · 지도 비교는 tools/layout/check_shop.py."""
import math
import re
from pathlib import Path

import pytest
import yaml
from repair_common import assets

ROOT = Path(__file__).resolve().parents[2]
SHOP = ROOT / 'isaacpjt/repair_shop'
CAT = assets.load_assets()
OWN = {n: a for n, a in CAT['assets'].items() if a.get('file') and not a.get('external')}

pytestmark = pytest.mark.skipif(not SHOP.exists(), reason='Isaac 폴더 없음')


def _yaml(path):
    return yaml.safe_load((ROOT / path).read_text(encoding='utf-8'))


def _sim():
    return {**_yaml('isaacpjt/repair_shop/sim_config.yaml'),
            **_yaml('repair_common/config/manipulation/skills.yaml')}


@pytest.mark.parametrize('name', OWN)
def test_one_file_per_asset(name):
    found = [p for p in ROOT.glob(f'*/**/{Path(OWN[name]["file"]).name}') if 'experiments' not in p.parts]
    assert found == [assets.asset_path(name)], f'{name}: 같은 에셋 파일은 {CAT["root"]} 에 한 벌만 둔다'


def test_unknown_or_missing_asset_fails_loudly(monkeypatch, tmp_path):
    with pytest.raises(KeyError, match='assets.yaml'):
        assets.asset_path('toolbox_C')
    monkeypatch.setenv('REPAIR_PROJECT_ROOT', str(tmp_path))
    with pytest.raises(FileNotFoundError):
        assets.asset_path('toolbox_A')


@pytest.mark.parametrize('name', ['toolbox_A', 'toolbox_B'])
def test_toolbox_is_narrow_without_handle(name):
    """두 번 되돌아간 적이 있다 (#76 · #97)."""
    text = assets.asset_path(name).read_text(encoding='utf-8')
    assert 'grasp:bodyWidth = 0.11' in text and CAT['assets'][name]['body_width_m'] == 0.110
    assert 'HandlePost' not in text and 'GripBar' not in text, f'{name}: 손잡이 있는 옛 파일로 돌아갔다'


def test_supply_items_are_in_catalog():
    items = _yaml('repair_common/config/locations.yaml')['items']
    missing = [i for i, c in items.items() if c.get('supply_skill') and i not in CAT['assets']]
    assert not missing


def test_isaac_code_uses_names_not_paths():
    """Isaac 코드 · 설정에 에셋 파일 이름을 직접 적지 않는다 (주석 · 설명 · 시험 제외)."""
    names = '|'.join(re.escape(a['file']) for a in OWN.values())
    literal = re.compile(rf"""['"/][^'"\n]*(?:{names})['"]""")
    allowed = {'unified_env.py', 'dual_grasp_planner.py', 'coop_bumper_demo.py'}      # 파일 이름으로 종류를 구분하는 곳
    bad = []
    for p in SHOP.rglob('*.py'):
        if p.name in allowed or p.name.startswith('test_') or 'tests' in p.parts:
            continue
        bad += [f'{p.relative_to(ROOT)}:{n}' for n, line in enumerate(p.read_text(encoding='utf-8').splitlines(), 1)
                if literal.search(line.split('#')[0])]
    assert not bad, f'shop_config.asset_path(이름) 을 쓴다: {bad}'
    sim_text = (SHOP / 'sim_config.yaml').read_text(encoding='utf-8')
    raw = [line.strip() for line in sim_text.splitlines() if re.match(r'\s*(?:bumper_)?usd:', line)]
    assert not raw, f'sim_config.yaml 은 usd 경로 대신 asset 이름을 쓴다: {raw}'
    used = re.findall(r'^\s*(?:bumper_)?asset: *([\w.]+)', (SHOP / 'sim_config.yaml').read_text(encoding='utf-8'), re.M)
    assert used and all(u in CAT['assets'] for u in used)


def test_supply_toolboxes_stand_in_front_of_the_rack():
    """집을 물품은 로봇이 서는 자리 앞에 있어야 한다 (옆으로 팔 길이 안)."""
    from repair_common.toolbox_slots import slot_specs

    sim = _sim()
    loc = _yaml('repair_common/config/locations.yaml')['locations']['toolbox_scan']
    slots = slot_specs(_yaml('repair_common/config/toolbox_slots.yaml'))
    assert len(slots) == 8
    assert len({tuple(slot['xy']) for slot in slots.values()}) == len(slots)
    for rack in {'tool_rack', 'tool_rack_2'}:
        assert sorted(slot['item'] for slot in slots.values() if slot['rack'] == rack) == [
            'toolbox_A', 'toolbox_A', 'toolbox_B', 'toolbox_B']
    assert sim['unified_env']['tool_table_set'] == 'toolbox'
    for name in ('toolbox_A', 'toolbox_B'):
        spec = sim['unified_env']['toolbox_table_items'][name]
        assert spec['prim'] == sim['items'][name]['prim'] and spec['asset'] == sim['items'][name]['asset'] == name
        slot, = (slot for slot in slots.values() if slot['prim'] == spec['prim'])
        assert slot['xy'] == spec['xy'] and slot['asset'] == spec['asset']
        dx, dy = spec['xy'][0] - loc['x'], spec['xy'][1] - loc['y']
        assert dx * math.cos(loc['yaw']) + dy * math.sin(loc['yaw']) > 0, name
        assert abs(-dx * math.sin(loc['yaw']) + dy * math.cos(loc['yaw'])) < 0.6, name


def test_spawn_matches_chargers():
    locs, robots = (_yaml(f'repair_common/config/{f}.yaml')[f] for f in ('locations', 'robots'))
    from repair_common.config_loader import ConfigLoader, RobotRegistry

    for r in RobotRegistry(ConfigLoader(ROOT / 'repair_common/config')).simulation_instances():
        home = locs[robots[r['name']]['home']]
        assert r['spawn'][:2] == [home['x'], home['y']], f'{r["name"]}: sim_config spawn 과 충전소 좌표가 다르다'


def test_coop_places_follow_the_stands():
    """거치대를 옮기면 로봇이 서는 자리도 같이 옮겨야 한다 (#97 에서 빠졌던 것)."""
    locs = _yaml('repair_common/config/locations.yaml')['locations']
    b = _sim()['unified_env']['bumper_transport']
    pickup = b['pickup_stand']['xy']
    receiving = b['receiving_stands']['lift_1_tray']['xy']
    for name, side in (('coop_stage_leader', -1.24), ('coop_stage_follower', 1.24)):
        assert math.dist((locs[name]['x'], locs[name]['y']), (pickup[0] + side, pickup[1] - 2.2)) < 0.01
    for name, side in (('bumper_rack_park_1', -1.24), ('bumper_rack_park_2', 1.24)):
        assert abs(locs[name]['x'] - (receiving[0] + side)) < 0.01
        assert abs(locs[name]['y'] - locs['lift_1_tray']['y']) < 0.01
        assert locs[name]['y'] < receiving[1]
