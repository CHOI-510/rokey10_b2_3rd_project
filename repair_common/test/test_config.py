"""yaml 일관성 검사 — 좌표 · 이름을 고친 뒤 PR 전에 꼭 돌린다.
장소 이름 오타 하나면 통합 날 로봇이 KeyError 로 멈추기 때문.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..')))
os.environ.setdefault('REPAIR_CONFIG_DIR', os.path.abspath(os.path.join(HERE, '..', 'config')))

from repair_common.config_loader import ConfigLoader, load_inventory, load_locations, load_robots  # noqa: E402

LOCS = load_locations()
ROBOTS = load_robots()
INV = load_inventory()
PLACES = LOCS['locations']
PRESETS = {'tray', 'bin', 'rack', 'observe'}


def test_every_location_has_xyyaw():
    for name, d in PLACES.items():
        assert set(d) >= {'x', 'y', 'yaw'}, name
        assert all(isinstance(d[k], (int, float)) for k in ('x', 'y', 'yaw')), name


def test_location_centers_are_not_duplicates_or_too_close():
    import math
    # Survey/standalone waypoints and refuges have separate roles from parking docks.
    # Audit these pairs individually and retain the parking spacing for all other pairs.
    survey_pairs = {
        ('toolbox_scan', 'tool_rack'),
        ('retail_shelf_scan', 'retail_shelf'),
        ('retail_trolley_demo', 'lift_1_tray'),
        ('retail_shelf', 'retail_shelf_search_start'),
    }
    refuge_routes = {
        ('coop_stage_follower', 'refuge_west'): 'bumper_route_west',
        ('bumper_rack_park_2', 'refuge_east'): 'bumper_route_rack',
    }
    entries = list(PLACES.items())
    for i, (name, pose) in enumerate(entries):
        for other_name, other in entries[i + 1:]:
            distance = math.hypot(pose['x'] - other['x'], pose['y'] - other['y'])
            assert distance > 0, f'{name} ↔ {other_name}: 중심 중복'
            pair = (name, other_name)
            if pair in survey_pairs:
                assert pose.get('status') == 'provisional' or other.get('status') == 'provisional'
                continue
            if pair in refuge_routes:
                # Evacuation rejects refuges inside the route being cleared.
                x0, y0, x1, y1 = LOCS['zones'][refuge_routes[pair]]['rect']
                assert x0 <= other['x'] <= x1 and y0 <= other['y'] <= y1
                continue
            assert distance >= 1.2, f'{name} ↔ {other_name}: {distance:.2f}m (중심 간격 최소 1.2m)'


def test_wait_points_exist_and_are_not_chained():
    import math
    for name, d in PLACES.items():
        if 'wait' in d:
            assert d['wait'] in PLACES, f'{name}: wait {d["wait"]} 없음'
            assert 'wait' not in PLACES[d['wait']], f'{d["wait"]} 에 또 wait 가 있음'
            wait = PLACES[d['wait']]
            distance = math.hypot(d['x'] - wait['x'], d['y'] - wait['y'])
            corridor = LOCS.get('lift_route_corridors', {}).get(name)
            if corridor:
                assert d['wait'] == corridor['waypoint']
                assert corridor['entry_x'][0] <= wait['x'] <= corridor['entry_x'][1]
                assert wait['y'] < corridor['entry_y_min'] < d['y']
                footprint = ConfigLoader().load('safety/navigation.yaml')['footprint_m']
                # Confirm room for both robots along the north/south corridor.
                extent = lambda yaw: max(abs(x * math.sin(yaw) + y * math.cos(yaw)) for x, y in footprint)
                assert d['y'] - wait['y'] > extent(d['yaw']) + extent(wait['yaw'])
                continue
            assert distance >= 1.5, f'{name} ↔ {d["wait"]}: {distance:.2f}m (최소 1.5m)'


def test_robot_homes_exist_and_unique():
    homes = [r['home'] for r in ROBOTS['robots'].values()]
    assert len(homes) == len(set(homes))
    for h in homes:
        assert h in PLACES, h


def test_workplace_trays_exist():
    for wp, d in LOCS['workplaces'].items():
        assert d.get('tray') in PLACES, f'{wp}: tray {d.get("tray")}'


def test_items_reference_real_places_and_items():
    items = LOCS['items']
    for name, c in items.items():
        assert c['pick_from'] == 'workplace' or c['pick_from'] in PLACES, name
        if 'place_preset' in c:
            assert c['place_preset'] in PRESETS, name
        if 'return_to' in c:
            assert c['return_to'] in PLACES and c['return_preset'] in PRESETS, name
        if 'return_item' in c:
            assert c['return_item'] in items, name


def test_inventory_items_known():
    for name, d in INV['inventory'].items():
        assert name in LOCS['items'], name
        assert d['location'] in PLACES, name
        assert d['count'] >= 0


def test_names_match_config():
    from repair_common import names
    for item in (names.PART_A, names.DRIVER, names.WASTE):
        assert item in LOCS['items']


def test_workplace_parks_exist_and_unique():
    import math
    seen = set()
    for wp, d in LOCS['workplaces'].items():
        tray = PLACES[d['tray']]
        parks = []
        for p in d.get('park', []):
            assert p in PLACES, f'{wp}: park {p} 없음'
            assert p not in seen, f'{p} 가 두 작업장에 있음'
            seen.add(p)
            pose = PLACES[p]
            distance = math.hypot(pose['x'] - tray['x'], pose['y'] - tray['y'])
            assert distance > 0, f'{name} ↔ {other_name}: 중심 중복'
            pair = (name, other_name)
            if pair in survey_pairs:
                assert pose.get('status') == 'provisional' or other.get('status') == 'provisional'
                continue
            if pair in refuge_routes:
                # Evacuation rejects refuges inside the route being cleared.
                x0, y0, x1, y1 = LOCS['zones'][refuge_routes[pair]]['rect']
                assert x0 <= other['x'] <= x1 and y0 <= other['y'] <= y1
                continue
            assert distance >= 1.2, f'{p} ↔ {d["tray"]}: {distance:.2f}m (최소 1.2m)'
            assert all(math.hypot(pose['x'] - other['x'], pose['y'] - other['y']) >= 1.2
                       for other in parks), f'{wp}: park 간 중심 거리 1.2m 미만'
            parks.append(pose)
    assert (LOCS.get('scenario') or {}).get('after_deliver', 'return') in ('stay', 'return')


def test_equipment_config():
    from repair_common.config_loader import load_equipment
    eq = load_equipment()['equipment']
    lifts = {k for k, v in eq.items() if v['kind'] == 'lift'}
    assert lifts, '리프트 없음'
    for k, v in eq.items():
        assert v['kind'] in ('lift', 'vehicle'), k
        assert v.get('ops'), k
        assert 'stop' not in v['ops'], f'{k}: stop 은 관제 공통 명령'
        if v['kind'] == 'vehicle':
            parking = set(load_equipment().get('parking') or [])
            assert set(v['ops']['enter']) <= lifts, f'{k}.enter: 리프트 이름만'
            assert set(v['ops']['exit']) <= parking, f'{k}.exit: 주차 자리 이름만'
            assert set(v['ops']['confirm']) == lifts | parking, f'{k}.confirm: 차가 설 수 있는 자리 전부'
            assert v.get('start') in lifts | parking, f'{k}.start'
    starts = [v['start'] for v in eq.values() if v['kind'] == 'vehicle']
    assert len(starts) == len(set(starts)), '차량 시작 위치가 겹침'
    for wp, d in LOCS['workplaces'].items():
        if d.get('lift'):
            assert d['lift'] in lifts, f'{wp}: lift {d["lift"]} 가 equipment.yaml 리프트가 아님'


def test_zones_and_routes():
    from repair_common.config_loader import load_equipment
    zones = LOCS.get('zones') or {}
    for z, c in zones.items():
        for p in (c or {}).get('places') or []:
            assert p in PLACES, f'{z}: places {p} 없음'
            w = PLACES[p].get('wait')
            assert w not in (c.get('places') or []), f'{z}: {p} 의 wait {w} 가 같은 구역 안'
        rect = (c or {}).get('rect')
        assert rect is None or (len(rect) == 4 and rect[0] < rect[2] and rect[1] < rect[3]), z
        if rect:
            for p in (c or {}).get('places') or []:
                wait = PLACES[p].get('wait')
                if wait:
                    wx, wy = PLACES[wait]['x'], PLACES[wait]['y']
                    assert not (rect[0] <= wx <= rect[2] and rect[1] <= wy <= rect[3]), \
                        f'{wait} 대기점이 {z} 잠금 구역 안'
    eq = load_equipment()
    routes = eq.get('routes') or {}
    lifts = {k for k, v in eq['equipment'].items() if v.get('kind') == 'lift'}
    for lift, zs in (routes.get('vehicle') or {}).items():
        assert lift in lifts, lift
        assert all(z in zones for z in zs), zs
    homes = {r['home'] for r in ROBOTS['robots'].values()}
    for z, c in zones.items():                                  # 충전소가 동선 안이면 차가 영영 못 들어감
        rect = (c or {}).get('rect')
        for h in homes:
            if rect:
                x, y = PLACES[h]['x'], PLACES[h]['y']
                assert not (rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]), f'{h} 가 {z} 안'


ITEM_CONSTANTS = ('PART_A', 'DRIVER', 'WRENCH', 'SOCKET_WRENCH', 'WASTE', 'FRONT_BUMPER', 'TOOL_SET_A', 'TOOL_SET_B',
                  'BULB_BOX', 'ENGINE_OIL', 'WASHER_FLUID', 'STOCK_BOX_S', 'STOCK_BOX_L')


def test_every_item_constant_is_configured():
    """names.py 품목 ID 는 전부 locations.yaml items 에 있어야 한다 (관제 · GUI · 웹은 items 로 목록을 만든다)."""
    from repair_common import names
    for const in ITEM_CONSTANTS:
        assert getattr(names, const) in LOCS['items'], const


def test_requestable_items_have_stock_rows_and_robots():
    """요청 가능한 품목은 재고 행이 있어야 하고(없으면 재고 검사를 건너뛴다), requires 에 맞는 로봇이 있어야 한다."""
    hardware = {r.get('hardware') for r in ROBOTS['robots'].values()}
    for name, c in LOCS['items'].items():
        if c.get('legacy'):
            assert name not in INV['inventory'], name
            continue
        if c['pick_from'] == 'workplace':
            continue
        assert name in INV['inventory'], f'{name}: inventory.yaml 행 없음'
        assert not c.get('requires') or c['requires'] in hardware, f'{name}: {c.get("requires")} 로봇 없음'
