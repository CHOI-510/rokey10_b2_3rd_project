"""Synthetic physical inputs with real ROS message classes."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sensor_input import SensorInput, _covariance, _wheel_message, _wheel_names


NAMES = ("fl", "fr", "rl", "rr")


def sample(time):
    return SimpleNamespace(is_valid=True, time=time, ang_vel_x=0., ang_vel_y=0.,
                           ang_vel_z=-0.5, lin_acc_x=0., lin_acc_y=0., lin_acc_z=9.81)


def test_joint_state_uses_measured_velocity_across_position_wrap():
    message = _wheel_message(1.25, NAMES, [3., -3., 0., 0.], [2.] * 4, None)
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == (1, 250_000_000)
    assert message.name == list(NAMES)
    assert list(message.velocity) == [2.] * 4
    assert not message.effort


@pytest.mark.parametrize("names", [NAMES[:3], ("fl", "fl", "rl", "rr")])
def test_invalid_wheel_names(names):
    with pytest.raises(ValueError):
        _wheel_names(names)


@pytest.mark.parametrize("rates", [[0.] * 3, [float("nan")] * 4])
def test_missing_or_invalid_wheel_data(rates):
    with pytest.raises(ValueError):
        _wheel_message(1., NAMES, [0.] * 4, rates, None)


def test_sample_validity_disconnect_and_reset():
    sensor = SensorInput.__new__(SensorInput)
    sensor.node = Mock()
    sensor.imu_interface = Mock()
    sensor.imu_path = "/Robot/Base/NavigationImu"
    sensor.imu_frame = "imu_link"
    sensor.angular_covariance = _covariance([0.1, 0.2, 0.3])
    sensor.linear_covariance = _covariance([0.4, 0.5, 0.6])
    sensor.period = 0.05
    sensor.imu_publisher = Mock()
    sensor.wheel_publisher = Mock()
    sensor._read_wheels = Mock()
    sensor.reset()
    sensor.step(0.)
    sensor.imu_interface.get_sensor_reading.return_value = sample(1.)
    sensor.step(1.)
    message = sensor.imu_publisher.publish.call_args.args[0]
    assert message.header.frame_id == "imu_link"
    assert message.angular_velocity.z == -0.5
    assert message.linear_acceleration.z == 9.81
    assert message.orientation_covariance[0] == -1.
    assert message.angular_velocity_covariance[8] == 0.3
    sensor.step(1.01)
    sensor._read_wheels.side_effect = RuntimeError("disconnected")
    sensor.step(1.1)  # stale IMU
    invalid = sample(1.2)
    invalid.lin_acc_z = float("nan")
    sensor.imu_interface.get_sensor_reading.return_value = invalid
    sensor.step(1.2)
    assert sensor.imu_publisher.publish.call_count == 1
    assert sensor.wheel_publisher.publish.call_count == 1
    sensor._read_wheels.side_effect = None
    sensor.imu_interface.get_sensor_reading.return_value = sample(0.1)
    sensor.step(0.1)
    assert sensor.imu_publisher.publish.call_count == 2
    assert sensor.wheel_publisher.publish.call_count == 2


@pytest.mark.parametrize("variances", [(0., 1., 1.), (1., float("inf"), 1.), (1., 1.)])
def test_reject_invalid_imu_covariance(variances):
    with pytest.raises(ValueError):
        _covariance(variances)


@pytest.mark.parametrize("seconds", [0., float("nan"), float("inf"), 1e300])
def test_reject_invalid_sensor_timestamp(seconds):
    with pytest.raises(ValueError):
        _wheel_message(seconds, NAMES, [0.] * 4, [0.] * 4, None)
