"""--preplace ITEM=X,Y,Z parsing for scenes that start with an item already delivered."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from simulation.core.preplace import parse_park_vehicles, parse_preplace  # noqa: E402

ITEMS = {'toolbox_A': {'prim': '/World/items/toolbox_A'}, 'legacy': {}}


def test_parses_item_and_position():
    assert parse_preplace(['toolbox_A=1.6664,2.5439,0.455'], ITEMS) == [('toolbox_A', [1.6664, 2.5439, 0.455])]
    assert parse_preplace([], ITEMS) == []


@pytest.mark.parametrize('entry', [
    'toolbox_A', 'toolbox_Z=1,2,3', 'legacy=1,2,3', 'toolbox_A=1,2', 'toolbox_A=1,2,x', 'toolbox_A=1,2,inf',
])
def test_rejects_malformed_entries(entry):
    with pytest.raises(ValueError, match='--preplace'):
        parse_preplace([entry], ITEMS)


EQUIPMENT = {'lift_1': {'kind': 'lift'}, 'lift_2': {'kind': 'lift'}, 'car_1': {'kind': 'vehicle'}, 'car_2': {'kind': 'vehicle'}}


def test_parses_parked_vehicles():
    assert parse_park_vehicles(['car_1=lift_1', 'car_2=lift_2'], EQUIPMENT) == {'car_1': 'lift_1', 'car_2': 'lift_2'}
    assert parse_park_vehicles([], EQUIPMENT) == {}


@pytest.mark.parametrize('entries', [
    ['car_1'], ['car_9=lift_1'], ['car_1=parking_1'], ['lift_1=lift_2'], ['car_1=lift_1', 'car_1=lift_2'],
    ['car_1=lift_1', 'car_2=lift_1'],
])
def test_rejects_bad_parked_vehicles(entries):
    with pytest.raises(ValueError, match='--park-vehicle'):
        parse_park_vehicles(entries, EQUIPMENT)
