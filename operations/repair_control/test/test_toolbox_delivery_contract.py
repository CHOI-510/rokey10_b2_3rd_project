from pathlib import Path
from types import SimpleNamespace

import yaml

from repair_control.task_manager import TaskManager


def test_toolbox_delivery_reserves_scan_then_place_then_home():
    root = Path(__file__).resolve().parents[3]
    locations = yaml.safe_load((root / 'repair_common/config/locations.yaml').read_text())
    task = SimpleNamespace(workplace='lift_1', toolbox_slots={})
    robot = SimpleNamespace(home='charge_A')
    steps = TaskManager(locations).plan_toolbox_delivery(task, 'toolbox_A', robot)
    assert [(step.kind, step.target) for step in steps] == [
        ('move', 'toolbox_scan'), ('toolbox_scan_pick', 'toolbox_A'),
        ('move', 'lift_1_tray'), ('place', 'toolbox_A'), ('home', 'charge_A'),
    ]
    assert steps[1].arg == locations['items']['toolbox_A']['pick_from']
    task.toolbox_slots['toolbox_A'] = 'tool_rack_2_a1'
    reserved = TaskManager(locations).plan_toolbox_delivery(task, 'toolbox_A', robot)
    assert reserved[1].arg == 'tool_rack_2'
