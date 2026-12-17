""" 신규 품목 관제 ID가 Isaac USD와 Detect 학습 클래스까지 연결되는지 검증한다. """
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
ITEM_IDS = ('toolbox_A', 'toolbox_B', 'bulb_box', 'engine_oil', 'washer_fluid')


def _yaml(relative_path):
    return yaml.safe_load((ROOT / relative_path).read_text())


def test_new_item_ids_connect_inventory_vision_and_isaac_assets():
    inventory = _yaml('repair_common/config/inventory.yaml')['inventory']
    locations = _yaml('repair_common/config/locations.yaml')['items']
    sim = _yaml('repair_common/config/manipulation/skills.yaml')
    isaac_items = sim['items']
    scene = _yaml('isaacpjt/repair_shop/sim_config.yaml')['unified_env']
    trays = _yaml('repair_common/config/robots/trays.yaml')
    assert set(ITEM_IDS[:2]) <= trays['layouts']['gripper'].keys()
    assert trays['profiles']['pocket']['default_slots']['gripper'] in trays['layouts']['gripper']
    from repair_common.assets import asset_path
    from repair_vision.model_catalog import ITEM_TO_MODEL

    assert set(ITEM_IDS) <= inventory.keys()
    assert set(ITEM_IDS) <= locations.keys()
    assert set(ITEM_IDS) <= isaac_items.keys()
    assert set(ITEM_IDS) <= ITEM_TO_MODEL.keys()

    for item in ITEM_IDS:
        assert locations[item]['pick_from'] == inventory[item]['location']
        assert inventory[item]['count'] == 0
        assert isaac_items[item]['prim'].startswith('/World/')
        if item == 'bulb_box':
            assert isaac_items[item]['blocked_reason'] == 'missing_item_usd'
            continue
        assert isaac_items[item]['asset'] == item
        assert isaac_items[item]['approach'] == 'top'
        assert asset_path(item).is_file()

    assert scene['tool_table_set'] == 'toolbox'
    assert set(ITEM_IDS[:2]) <= scene['toolbox_table_items'].keys()
    assert 'stock_box_s' not in ITEM_TO_MODEL and 'stock_box_l' not in ITEM_TO_MODEL
