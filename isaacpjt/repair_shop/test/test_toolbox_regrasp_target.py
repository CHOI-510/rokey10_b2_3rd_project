"""The pocket regrasp follows the toolbox where it rests, not where it was inserted."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def arm(monkeypatch):
    path = Path(__file__).resolve().parents[1] / 'arm_link.py'
    monkeypatch.syspath_prepend(str(path.parent))
    spec = importlib.util.spec_from_file_location('regrasp_arm_link', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _yaw(deg):
    half = np.deg2rad(deg) / 2.0
    return np.array([np.cos(half), 0.0, 0.0, np.sin(half)])


def _case(arm, monkeypatch, *, shift, extra_yaw_deg):
    slot_pos, slot_q = np.array([2.0, 3.0, 0.4]), _yaw(90.0)
    body_offset = np.array([0.10, 0.0, 0.0])
    grasp_pos, grasp_q = np.array([0.10, 0.0, 0.20]), _yaw(30.0)       # 0.20 m above the body origin
    payload = {'item_id': 'toolbox_A', 'item_rb': 'body', 'in_base_tray': True,
               'toolbox_slot_pose': (grasp_pos, grasp_q), 'toolbox_slot_body_offset': body_offset,
               'toolbox_slot_orientation': np.array([1.0, 0.0, 0.0, 0.0])}
    body_pos = slot_pos + arm.q_rot(slot_q, body_offset) + np.asarray(shift, dtype=float)
    body_q = arm.q_mul(_yaw(extra_yaw_deg), slot_q)
    poses = {'slot': (slot_pos, slot_q), 'body': (body_pos, body_q)}
    monkeypatch.setattr(arm, 'world_pose', poses.get)
    return arm.toolbox_regrasp_target({'base_tray_slots': {'toolbox_A': 'slot'}}, payload), body_pos, slot_q


def test_unmoved_box_reproduces_the_recorded_grasp(arm, monkeypatch):
    target, body_pos, slot_q = _case(arm, monkeypatch, shift=(0.0, 0.0, 0.0), extra_yaw_deg=0.0)
    pos, quat, shift, tilt = target
    assert np.allclose(pos, body_pos + [0.0, 0.0, 0.20], atol=1e-9)
    assert abs(float(np.dot(quat, arm.q_mul(slot_q, _yaw(30.0))))) == pytest.approx(1.0)
    assert shift == pytest.approx(0.0, abs=1e-9) and tilt == pytest.approx(0.0, abs=1e-4)


def test_shifted_and_turned_box_moves_the_grasp_with_it(arm, monkeypatch):
    target, body_pos, slot_q = _case(arm, monkeypatch, shift=(0.02, -0.01, 0.0), extra_yaw_deg=4.0)
    pos, quat, shift, tilt = target
    assert np.allclose(pos, body_pos + [0.0, 0.0, 0.20], atol=1e-9)    # still directly above the box origin
    assert abs(float(np.dot(quat, arm.q_mul(_yaw(4.0), arm.q_mul(slot_q, _yaw(30.0)))))) == pytest.approx(1.0)
    assert shift == pytest.approx(np.hypot(0.02, 0.01)) and tilt == pytest.approx(4.0, abs=1e-6)


@pytest.mark.parametrize(('shift', 'yaw'), [((0.05, 0.0, 0.0), 0.0), ((0.0, 0.0, 0.0), 12.0)])
def test_box_that_left_the_pocket_is_refused(arm, monkeypatch, shift, yaw):
    target, _, _ = _case(arm, monkeypatch, shift=shift, extra_yaw_deg=yaw)
    assert target is None
