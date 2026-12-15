import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from sensor_msgs.msg import JointState

from repair_navigation.wheel_kinematics import (
    MecanumKinematics, classify_interval, integrate_body_twist, interval_seconds,
    reorder_joint_values,
)
from repair_navigation.wheel_odometry import WheelOdometry


# Synthetic test matrix only; it is not a robot calibration or runtime default.
MATRIX = np.asarray([
    [10.0, -10.0, -5.0],
    [10.0, 10.0, 5.0],
    [10.0, 10.0, -5.0],
    [10.0, -10.0, 5.0],
])
KIN = MecanumKinematics(MATRIX)


def test_position_odometry_handles_wrapped_encoder_positions():
    names = ['fl', 'fr', 'rl', 'rr']
    node = SimpleNamespace(
        stamp_seconds=WheelOdometry.stamp_seconds,
        get_parameter=Mock(return_value=SimpleNamespace(value=False)),
        baseline_valid=True, last_stamp=1.0,
        last_positions=np.array([math.tau - 0.05, 0.0, 0.0, 0.0]),
        prefer_position_deltas=True, max_dt=0.5, wheel_names=names,
        kinematics=KIN, x=0.0, y=0.0, yaw=0.0, publish=Mock(),
    )
    msg = JointState(name=names, position=[0.05, 0.1, 0.1, 0.1], velocity=[1.0]*4)
    msg.header.stamp.sec = 1
    msg.header.stamp.nanosec = 100_000_000

    WheelOdometry.on_joint_state(node, msg)

    assert node.publish.call_args.args[1:] == pytest.approx((0.1, 0.0, 0.0))


@pytest.mark.parametrize('twist', [
    (1.0, 0.0, 0.0),       # forward
    (0.0, 1.0, 0.0),       # lateral
    (0.0, 0.0, 1.0),       # in-place rotation
    (1.0, 1.0, 0.0),       # diagonal
])
def test_forward_kinematics_for_cardinal_and_diagonal_motion(twist):
    rates = KIN.inverse_kinematics(*twist)
    assert KIN.forward(rates) == pytest.approx(twist)


def test_inverse_forward_round_trip():
    twists = [(0.3, -0.8, 0.4), (-1.1, 0.2, -0.7), (0.0, 0.0, 0.0)]
    for twist in twists:
        assert KIN.forward(KIN.inverse_kinematics(*twist)) == pytest.approx(twist)


def test_ros_flat_parameter_matrix_uses_row_major_order():
    flat = MecanumKinematics(MATRIX.reshape(-1).tolist())
    assert flat.forward(flat.inverse_kinematics(0.4, -0.2, 0.7)) == pytest.approx((0.4, -0.2, 0.7))


def test_joint_state_reordered_by_configured_wheel_names():
    names = ['rr', 'front_left', 'rear_left', 'front_right', 'other']
    values = [4.0, 1.0, 3.0, 2.0, 100.0]
    ordered = reorder_joint_values(names, values, ['front_left', 'front_right', 'rear_left', 'rr'])
    assert ordered == pytest.approx([1.0, 2.0, 3.0, 4.0])


@pytest.mark.parametrize('names,values', [
    (['front_left', 'front_right'], [1.0, 2.0]),
    (['fl', 'fl', 'rr', 'rl'], [1.0, 2.0, 3.0, 4.0]),
])
def test_missing_or_duplicate_joints_are_rejected(names, values):
    with pytest.raises(ValueError):
        reorder_joint_values(names, values, ['fl', 'fr', 'rl', 'rr'])


def test_invalid_matrix_is_rejected():
    with pytest.raises(ValueError):
        MecanumKinematics([])
    with pytest.raises(ValueError):
        MecanumKinematics(np.ones((4, 3)))  # rank deficient


def test_timestamp_interval_rejects_zero_backward_and_large_dt():
    assert interval_seconds(None, 1.0, 0.5) is None
    assert interval_seconds(1.0, 1.1, 0.5) == pytest.approx(0.1)
    assert interval_seconds(1.0, 1.0, 0.5) is None
    assert interval_seconds(1.1, 1.0, 0.5) is None
    assert interval_seconds(1.0, 2.0, 0.5) is None


def test_node_interval_policy_distinguishes_first_backward_and_excessive_gaps():
    assert classify_interval(None, 1.0, 0.5) == ('first', None)
    assert classify_interval(1.0, 1.1, 0.5) == ('valid', pytest.approx(0.1))
    assert classify_interval(1.1, 1.0, 0.5) == ('backward', None)
    assert classify_interval(1.0, 2.0, 0.5) == ('excessive', 1.0)


def test_body_twist_integrates_translation_and_wraps_yaw():
    assert integrate_body_twist(0, 0, 0, 1, 0, 0, 2) == pytest.approx((2, 0, 0))
    x, y, yaw = integrate_body_twist(0, 0, math.pi / 2, 1, 0, 0, 1)
    assert (x, y, yaw) == pytest.approx((0, 1, math.pi / 2))
    _, _, wrapped = integrate_body_twist(0, 0, math.pi - 0.1, 0, 0, 1, 0.2)
    assert wrapped == pytest.approx(-math.pi + 0.1)
