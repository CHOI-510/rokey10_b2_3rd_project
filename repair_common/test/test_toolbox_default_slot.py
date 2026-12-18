"""Unreserved toolbox requests resolve to the slot that holds the scene's own item prim."""
from pathlib import Path

import yaml

from repair_common.toolbox_slots import default_slot

CONFIG = yaml.safe_load(
    (Path(__file__).resolve().parents[1] / 'config/toolbox_slots.yaml').read_text(encoding='utf-8'))


def test_default_slot_is_the_first_rack_position_of_each_toolbox():
    for item, xy in (('toolbox_A', [5.183466, -8.08]), ('toolbox_B', [6.183466, -8.08])):
        slot = default_slot(CONFIG, item)
        assert slot['rack'] == 'tool_rack' and slot['prim'] == f'/World/items/{item}'
        assert slot['xy'] == xy


def test_default_slot_is_absent_for_other_items():
    assert default_slot(CONFIG, 'engine_oil') is None
