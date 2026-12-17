from repair_common.config_loader import load_capabilities, load_inventory, load_locations
from repair_control.capabilities import Capabilities
from repair_control.inventory import Inventory


def test_real_profile_rejects_unready_skills_but_keeps_legacy():
    caps, items = Capabilities(load_capabilities(), 'real'), load_locations()['items']
    assert caps.check_item_supply(items['toolbox_A']) is None            # 기존 PickPlace 흐름
    assert caps.check_item_supply(items['stock_box_s']).startswith('UNSUPPORTED')
    assert caps.check_item_supply(items['stock_box_l']).startswith('UNSUPPORTED')
    assert caps.check_item_supply(items['bulb_box']).startswith('UNSUPPORTED')
    assert caps.check_feature('assist').startswith('UNSUPPORTED')


def test_fake_profile_enables_everything():
    caps = Capabilities(load_capabilities(), 'fake')
    assert caps.manip_task and caps.check_item_supply(load_locations()['items']['bulb_box']) is None
    assert caps.check_item_supply(load_locations()['items']['stock_box_l']) is None
    assert caps.check_feature('assist') is None and caps.sensor_ok('nav_camera')


def test_nav_camera_follows_live_topic():
    caps = Capabilities(load_capabilities(), 'real')
    assert not caps.sensor_ok('nav_camera')
    caps.live_sensors.add('nav_camera')
    assert caps.sensor_ok('nav_camera')


def test_apply_demo_is_explicit_and_changes_only_listed_items():
    cfg = load_inventory()
    inv = Inventory(cfg)
    assert inv.items['bulb_box']['count'] == 0                         # 로드만으로는 덮어쓰지 않음
    saved = []
    inv.on_change = lambda i, c: saved.append((i, c))
    changes = inv.apply_demo(cfg['demo'])
    for item in ('bulb_box', 'toolbox_A', 'toolbox_B', 'front_bumper'):
        assert inv.items[item]['count'] == cfg['demo'][item]['count']
    assert not {'part_A', 'driver', 'wrench', 'socket_wrench'} & inv.items.keys()
    bulb_count = cfg['demo']['bulb_box']['count']
    assert ('bulb_box', 0, bulb_count) in changes and ('bulb_box', bulb_count) in saved


def test_pocket_cleanup_is_visible_to_clients_without_enabling_generic_cleanup():
    from types import SimpleNamespace
    from repair_control.capabilities import Capabilities, supports_toolbox_cleanup

    caps = Capabilities({'capabilities': {'features': {'cleanup': False}}})
    node = SimpleNamespace(toolbox_staged=True, mover=SimpleNamespace(name='reservations'))
    live = {entry.name: entry for entry in caps.to_msgs(toolbox_cleanup=supports_toolbox_cleanup(node))}
    assert live['feature.cleanup'].enabled
    assert not caps.feature_ok('cleanup')
    node.mover.name = 'rmf'
    assert not next(msg for msg in caps.to_msgs(toolbox_cleanup=supports_toolbox_cleanup(node))
                    if msg.name == 'feature.cleanup').enabled
