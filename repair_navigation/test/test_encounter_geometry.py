import math

import pytest

from repair_navigation.encounter_geometry import (
    CostGrid, Footprint, RobotPose, choose_lateral_yield, predicted_encounter, safe_retreat,
)


FOOTPRINT = Footprint(.52, .42)
FIRST = RobotPose('robot1', -1.5, 0, 0, FOOTPRINT)
SECOND = RobotPose('robot2', 1.5, 0, math.pi, FOOTPRINT)


def hallway(*bays, block_rear=False):
    cells = []
    for row in range(60):
        for col in range(100):
            x, y = -5 + (col + .5) * .1, -3 + (row + .5) * .1
            clear = abs(y) < .65 or any(abs(x - bay) < .8 and 0 < y < 1.9 for bay in bays)
            cells.append(0 if clear and (not block_rear or abs(x) < 2.2) else 100)
    return CostGrid(-5, -3, .1, 100, 60, cells)


@pytest.mark.parametrize(
    'bays, expected',
    [((-1.5,), 'robot1'), ((1.5,), 'robot2'), ((-1.5, 1.5), 'robot1'), ((), None)],
)
def test_yield_picks_reachable_bay_once_for_either_robot(bays, expected):
    choice = choose_lateral_yield(FIRST, SECOND, hallway(*bays), margin=.08, max_shift=1.6)
    if expected is None:
        assert choice is None
    else:
        assert choice.robot_id == expected
        assert choice.waiting_robot_id != expected
        assert choice.y >= 1.0
        assert choice.motion == ('left' if expected == 'robot1' else 'right')


def test_retreat_requires_entire_footprint_to_fit():
    choice = safe_retreat(FIRST, SECOND, hallway(), margin=.08, distance=.6)
    assert choice is not None and choice.x == pytest.approx(-2.1)
    assert safe_retreat(FIRST, SECOND, hallway(block_rear=True), margin=.08, distance=.6) is None


def test_encounter_requires_closing_trajectories():
    assert predicted_encounter(FIRST, SECOND, (.6, 0), (-.6, 0), horizon=2., margin=.08)
    assert not predicted_encounter(FIRST, SECOND, (-.6, 0), (.6, 0), horizon=2., margin=.08)
