from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from tf2_ros import LookupException

from repair_navigation import drive_gate


WHEELS = ['w1', 'w2', 'w3', 'w4']


@pytest.fixture
def rig(monkeypatch):
    def make(sensor=True):
        clock = SimpleNamespace(ns=2_000_000_000, wall=10.0)
        monkeypatch.setattr(drive_gate.time, 'monotonic', lambda: clock.wall)
        node = Mock()
        node.count_publishers.return_value = 1
        node.declare_parameter.side_effect = lambda name, default: SimpleNamespace(
            value=WHEELS if name == 'sensor_wheel_names' else default)
        node.get_clock().now.side_effect = lambda: SimpleNamespace(nanoseconds=clock.ns)
        buffer = Mock()

        def transform(*_args):
            result = TransformStamped()
            result.header.stamp.sec, result.header.stamp.nanosec = divmod(clock.ns, 1_000_000_000)
            result.transform.rotation.w = 1.0
            return result

        buffer.lookup_transform.side_effect = transform
        gate = drive_gate.DriveGate(node, buffer, sensor)

        def feed(skip=None):
            messages = {
                'imu': Imu(),
                'joints': JointState(name=WHEELS, velocity=[0.0] * 4),
                'odom': Odometry(child_frame_id='base_link'),
            }
            messages['imu'].header.frame_id = 'base_link'
            messages['odom'].header.frame_id = 'odom'
            messages['odom'].pose.pose.orientation.w = 1.0
            for name, message in messages.items():
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(clock.ns, 1_000_000_000)
                if name != skip:
                    getattr(gate, name)(message)
            return messages

        return gate, clock, feed, buffer

    return make


@pytest.mark.parametrize(('ros_sensor', 'isaac_mode', 'ready'), [
    (False, 'ground_truth', True), (True, 'sensor', True),
    (True, 'ground_truth', False), (False, 'sensor', False),
    (False, 'parked', False), (True, 'parked', False),
])
def test_mode_matrix(rig, ros_sensor, isaac_mode, ready):
    gate, _, feed, _ = rig(ros_sensor)
    assert not gate.begin()
    gate.receive_mode(String(data=f'{isaac_mode}:simulation-session'))
    if ros_sensor:
        feed()
    assert gate.begin() is ready


@pytest.mark.parametrize('missing', ['imu', 'joints', 'odom'])
def test_each_input_is_required(rig, missing):
    gate, _, feed, _ = rig()
    gate.receive_mode(String(data='sensor:startup'))
    feed(skip=missing)
    assert not gate.begin()


def test_pause_and_recovery_do_not_restart_a_goal(rig):
    gate, clock, feed, _ = rig()
    gate.receive_mode(String(data='sensor:startup'))
    feed()
    assert gate.begin()
    command = Twist()
    command.linear.x = 0.4
    gate.command(command)
    gate.publisher.publish.assert_called_with(command)

    clock.wall += 0.4
    gate.tick()
    gate.publisher.publish.assert_called_with(Twist())

    clock.ns += 400_000_000
    feed()
    gate.publisher.reset_mock()
    gate.command(command)
    assert all(call.args[0] == Twist() for call in gate.publisher.publish.call_args_list)
    with pytest.raises(RuntimeError, match='clock'):
        gate.require_healthy()
    gate.end()
    assert gate.begin()


@pytest.mark.parametrize('defect', ['nan', 'inf', 'duplicate', 'future', 'old', 'tf', 'reset', 'session'])
def test_invalid_input_latches_active_goal(rig, defect):
    gate, clock, feed, buffer = rig()
    gate.receive_mode(String(data='sensor:startup'))
    messages = feed()
    assert gate.begin()
    if defect == 'tf':
        buffer.lookup_transform.side_effect = LookupException()
    elif defect == 'reset':
        clock.ns -= 1_000_000_000
    elif defect == 'session':
        gate.receive_mode(String(data='sensor:restarted'))
    else:
        msg = messages['imu']
        if defect == 'nan':
            msg.angular_velocity.z = float('nan')
        if defect == 'inf':
            msg.linear_acceleration.x = float('inf')
        if defect == 'future':
            msg.header.stamp.sec += 1
        if defect == 'old':
            msg.header.stamp.sec -= 1
        gate.imu(msg)
    with pytest.raises(RuntimeError, match='Drive blocked'):
        gate.require_healthy()
    gate.publisher.publish.assert_called_with(Twist())


def test_relay_owns_one_final_publisher(rig):
    gate, _, _, _ = rig(False)
    calls = gate.node.create_publisher.call_args_list
    assert [(call.args[0], call.args[1]) for call in calls] == [(Twist, 'cmd_vel')]
    assert gate.node.create_subscription.call_args_list[0].args[1] == 'cmd_vel_monitored'
    assert not {'imu', 'wheel_states'} & {
        call.args[1] for call in gate.node.create_subscription.call_args_list}


def test_multiple_mode_publishers_stop_the_relay(rig):
    gate, _, _, _ = rig(False)
    gate.receive_mode(String(data='ground_truth:first'))
    assert gate.begin()
    gate.node.count_publishers.return_value = 2
    with pytest.raises(RuntimeError, match='multiple Isaac'):
        gate.require_healthy()
    gate.publisher.publish.assert_called_with(Twist())


def test_imu_loss_with_live_clock_wheels_and_ekf(rig):
    gate, clock, feed, _ = rig()
    gate.receive_mode(String(data='sensor:startup'))
    feed()
    assert gate.begin()
    for _ in range(4):
        clock.wall += 0.1
        clock.ns += 100_000_000
        feed(skip='imu')
        gate.tick()
    with pytest.raises(RuntimeError, match='imu missing'):
        gate.require_healthy()


def test_collision_monitor_silence_stops_last_forwarded_nonzero(rig):
    gate, clock, _, _ = rig(False)
    gate.receive_mode(String(data='ground_truth:startup'))
    assert gate.begin()
    command = Twist()
    command.linear.x = 0.25
    gate.command(command)
    gate.publisher.publish.assert_called_with(command)
    clock.wall += 0.4
    gate.tick()
    gate.publisher.publish.assert_called_with(Twist())
    gate.command(command)
    gate.publisher.publish.assert_called_with(Twist())
    with pytest.raises(RuntimeError, match='command stream expired'):
        gate.require_healthy()


def test_fresh_relay_does_not_forward_old_sensor_goal(rig):
    gate, _, feed, _ = rig()
    gate.receive_mode(String(data='sensor:startup'))
    feed()
    old_command = Twist()
    old_command.linear.x = 0.25
    gate.publisher.reset_mock()
    gate.command(old_command)
    gate.publisher.publish.assert_not_called()
