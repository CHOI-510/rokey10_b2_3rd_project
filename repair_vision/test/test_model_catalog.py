from pathlib import Path

import yaml

from repair_vision.model_catalog import ITEM_TO_MODEL, resolve_item_model


REPO = Path(__file__).resolve().parents[2]


def test_inventory_items_select_the_supplied_model_and_exact_class():
    with (REPO / 'repair_common/config/inventory.yaml').open(encoding='utf-8') as stream:
        inventory = yaml.safe_load(stream)['inventory']

    expected = {
        'toolbox_A': ('toolbox_AB', 'toolbox_A'),
        'toolbox_B': ('toolbox_AB', 'toolbox_B'),
        'bulb_box': ('retail_3cls', 'bulb_box'),
        'engine_oil': ('retail_3cls', 'engine_oil'),
        'washer_fluid': ('retail_3cls', 'washer_fluid'),
    }
    paths = {
        'toolbox_weights': '/models/toolbox_AB_seg_best.pt',
        'retail_weights': '/models/retail_3cls_seg_best.pt',
    }
    for item, (group, class_name) in expected.items():
        assert item in inventory
        target = resolve_item_model(item, legacy_weights='/models/legacy.pt', **paths)
        assert target == (group, paths['toolbox_weights' if group == 'toolbox_AB' else 'retail_weights'], class_name)
        assert ITEM_TO_MODEL[item].class_name == class_name


def test_unmodeled_inventory_items_are_rejected_without_fallback():
    with (REPO / 'repair_common/config/inventory.yaml').open(encoding='utf-8') as stream:
        inventory = yaml.safe_load(stream)['inventory']

    for item in ('stock_box_s', 'stock_box_l', 'not_an_inventory_item'):
        assert item in inventory or item == 'not_an_inventory_item'
        assert resolve_item_model(
            item,
            legacy_weights='/models/legacy.pt',
            toolbox_weights='/models/toolbox_AB_seg_best.pt',
            retail_weights='/models/retail_3cls_seg_best.pt',
        ) is None


def test_model_launch_paths_and_depth_fallback_off_are_exposed():
    pc_c = (REPO / 'repair_bringup/launch/pc_c.launch.py').read_text(encoding='utf-8')
    up = (REPO / 'repair_bringup/launch/up.launch.py').read_text(encoding='utf-8')
    assert "DeclareLaunchArgument('toolbox_weights', default_value='')" in pc_c
    assert "DeclareLaunchArgument('retail_weights', default_value='')" in pc_c
    assert "DeclareLaunchArgument('depth_fallback', default_value='off')" in pc_c
    for name in ('toolbox_weights', 'retail_weights', 'depth_fallback'):
        assert f"d('{name}'," in up
        assert f"'{name}': arg('{name}')" in up


def test_predictor_model_cache_loads_once_per_normalized_path_and_device(monkeypatch, tmp_path):
    from synthetic import seg13_predict_api

    loaded = []

    class FakeYOLO:
        def __init__(self, path):
            loaded.append(path)

    monkeypatch.setattr(seg13_predict_api, 'YOLO', FakeYOLO)
    monkeypatch.setattr(seg13_predict_api, '_MODEL', {})
    path = tmp_path / 'model.pt'
    first = seg13_predict_api._get(str(path), 'cpu')
    second = seg13_predict_api._get(str(tmp_path / '.' / 'model.pt'), 'cpu')
    assert first is second
    assert len(loaded) == 1
