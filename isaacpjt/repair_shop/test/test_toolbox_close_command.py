"""Pocket-retrieval clamp: ramp to the finger angle verified at the first pick, then wait until still."""
import importlib.util
from pathlib import Path

import pytest


@pytest.fixture
def arm_link(monkeypatch):
    path = Path(__file__).resolve().parents[1] / 'arm_link.py'
    monkeypatch.syspath_prepend(str(path.parent))
    spec = importlib.util.spec_from_file_location('close_command_arm_link', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_command_ramps_to_hold_and_stays(arm_link):
    hold = 0.159
    commands = [arm_link.toolbox_close_command(tick, hold, [])[0] for tick in range(1, 12)]
    assert commands[0] == pytest.approx(0.03)
    assert commands == sorted(commands)
    assert commands[-1] == pytest.approx(hold)
    assert max(commands) <= hold


def test_not_settled_while_finger_still_moves(arm_link):
    moving = [0.10, 0.11, 0.12, 0.13]
    assert arm_link.toolbox_close_command(40, 0.159, moving)[1] is False


def test_not_settled_before_ramp_and_dwell_finish(arm_link):
    still = [0.131, 0.131, 0.131, 0.131]
    assert arm_link.toolbox_close_command(10, 0.159, still)[1] is False


def test_settled_after_dwell_when_finger_is_still(arm_link):
    still = [0.131, 0.1312, 0.1311, 0.131]
    assert arm_link.toolbox_close_command(18, 0.159, still)[1] is True
