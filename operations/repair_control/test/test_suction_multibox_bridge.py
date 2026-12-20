"""Unit tests for Stage 5 suction multi-box capacity, prim selection, and LIFO delivery planning."""
from types import SimpleNamespace

from repair_common.config_loader import ConfigLoader, load_locations
from repair_common.stock_approach import suction_fits_trip
from repair_control.task_manager import TaskManager


def test_skills_yaml_suction_trip_capacity_matches_spec():
    skills = ConfigLoader().load('manipulation/skills.yaml')
    cap = skills['suction_trip_capacity']
    assert cap == [['L', 'L'], ['L', 'S', 'S'], ['S', 'S', 'S']]
    for valid in (
        ['stock_box_l'],
        ['stock_box_l', 'stock_box_l'],
        ['stock_box_s'],
        ['stock_box_s', 'stock_box_s'],
        ['stock_box_s', 'stock_box_s', 'stock_box_s'],
        ['stock_box_l', 'stock_box_s'],
        ['stock_box_l', 'stock_box_s', 'stock_box_s'],
    ):
        assert suction_fits_trip(valid, cap), valid
    for invalid in (
        [],
        ['stock_box_l', 'stock_box_l', 'stock_box_s'],
        ['stock_box_l', 'stock_box_l', 'stock_box_l'],
        ['stock_box_s', 'stock_box_s', 'stock_box_s', 'stock_box_s'],
        ['stock_box_l', 'stock_box_s', 'stock_box_s', 'stock_box_s'],
        ['bulb_box'],
    ):
        assert not suction_fits_trip(invalid, cap), invalid
    r3 = skills['suction_transfers']['robot3']
    assert r3['stock_box_l']['arm_path_surveyed'] is True
    assert r3['stock_box_s']['arm_path_surveyed'] is True
    assert r3['stock_box_l']['workbenches']['lift_1_tray']['column_offsets_x_m'] == [0.78, 1.06, 0.48]
    assert len(r3['stock_box_l']['candidate_prims']) == 3
    assert len(r3['stock_box_s']['candidate_prims']) == 3


def test_locations_yaml_retail_single_and_suction_groups():
    items = load_locations()['items']
    for item in ('bulb_box', 'engine_oil', 'washer_fluid'):
        assert items[item]['request_group'] == 'retail_single'
        assert items[item]['max_total'] == 1
    for item in ('stock_box_l', 'stock_box_s'):
        assert items[item]['request_group'] == 'suction_boxes'
    for item in ('toolbox_A', 'toolbox_B'):
        assert items[item]['request_group'] == 'toolboxes'


def test_plan_suction_delivery_packs_l_first_and_unloads_lifo():
    tm = TaskManager(load_locations())
    robot = SimpleNamespace(id='robot3', home='charge_C')
    task = tm.create(['stock_box_s', 'stock_box_l', 'stock_box_s'], 'lift_1', [robot])
    steps = tm.plan_suction_delivery(task, task.items, robot)
    assert [(s.kind, s.target) for s in steps] == [
        ('move', 'stock'), ('stock_pick', 'stock_box_l'),
        ('move', 'stock'), ('stock_pick', 'stock_box_s'),
        ('move', 'stock'), ('stock_pick', 'stock_box_s'),
        ('move', 'lift_1_tray'),
        ('place', 'stock_box_s'),
        ('place', 'stock_box_s'),
        ('place', 'stock_box_l'),
        ('home', 'charge_C'),
    ]


def test_suction_held_loads_helpers():
    import sys
    from pathlib import Path

    shop = str(Path(__file__).resolve().parents[3] / 'isaacpjt' / 'repair_shop')
    if shop not in sys.path:
        sys.path.insert(0, shop)
    from arm_skills.suction_transfer import held_loads, select_stock_prim, suction_can_load, sync_held_loads

    skills = ConfigLoader().load('manipulation/skills.yaml')
    profile_l = skills['suction_transfers']['robot3']['stock_box_l']
    held = {}
    p1 = select_stock_prim(profile_l, held)
    assert p1 == '/World/LargeWarehouse/StockBox_1_1_1_L'
    assert suction_can_load(held, 'stock_box_l', skills) is True
    sync_held_loads(held, [{'item': p1, 'item_id': 'stock_box_l', 'in_base_tray': True}])
    assert held['item'] == p1 and held['item_id'] == 'stock_box_l' and held['in_base_tray'] is True
    assert select_stock_prim(profile_l, held) == '/World/LargeWarehouse/StockBox_1_1_0_L'
    assert suction_can_load(held, 'stock_box_l', skills) is True
    assert suction_can_load(held, 'stock_box_s', skills) is True
    loads = held_loads(held)
    loads.append({'item': '/World/LargeWarehouse/StockBox_1_1_4_S', 'item_id': 'stock_box_s', 'in_base_tray': True})
    sync_held_loads(held, loads)
    assert suction_can_load(held, 'stock_box_s', skills) is True
    assert suction_can_load(held, 'stock_box_l', skills) is False
    sync_held_loads(held, [])
    assert held == {}
