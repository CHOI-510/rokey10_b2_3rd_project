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
    def make(sensor=True, vision=False):
        clock = SimpleNamespace(ns=2_000_000_000, wall=10.0)
        monkeypatch.setattr(drive_gate.time, 'monotonic', lambda: clock.wall)
        node = Mock()
        node.count_publishers.return_value = 1
        node.declare_parameter.side_effect = lambda name, default: SimpleNamespace(
            value={'sensor_wheel_names': WHEELS, 'vision_slowdown': vision}.get(name, default))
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


def test_duplicate_final_publisher_blocks_motion(rig):
    gate, _, _, _ = rig(sensor=False)
    gate.receive_mode(String(data='ground_truth:test'))
    gate.node.count_publishers.side_effect = lambda name: 2 if name == 'cmd_vel' else 1
    assert not gate.begin()
    assert gate.publisher.publish.call_args.args[0].linear.x == 0.0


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


@pytest.mark.parametrize(('sensor', 'mode', 'expiry'), [
    (True, 'sensor', 0.4),
    (False, 'ground_truth', 2.6),
])
def test_collision_monitor_silence_stops_last_forwarded_nonzero(rig, sensor, mode, expiry):
    gate, clock, feed, _ = rig(sensor)
    gate.receive_mode(String(data=f'{mode}:startup'))
    if sensor:
        feed()
    assert gate.begin()
    command = Twist()
    command.linear.x = 0.25
    gate.command(command)
    gate.publisher.publish.assert_called_with(command)
    for _ in range(2):
        clock.wall += expiry / 2
        if sensor:
            clock.ns += round(expiry * 5e8)
            feed()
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


class FakeResetClient:
    def __init__(self, ready=True):
        self.ready = ready
        self.futures = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, _request):
        future = Future()
        self.futures.append(future)
        return future


class Future:
    def __init__(self):
        self.callbacks, self.error, self.done = [], None, False

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        if self.error:
            raise self.error
        return object()

    def finish(self, error=None):
        self.error, self.done = error, True
        for callback in self.callbacks:
            callback(self)


def reversed_clock(rig, ready=True):
    gate, clock, feed, buffer = rig()
    client = gate.reset_client = FakeResetClient(ready)
    gate.receive_mode(String(data='sensor:startup'))
    feed()
    assert gate.begin()
    clock.ns -= 1_000_000_000
    gate.tick()
    with pytest.raises(RuntimeError, match='clock reset'):
        gate.require_healthy()       # the active goal is latched faulted
    gate.end()                       # MoveTo aborts; new goals face the reset gate
    return gate, clock, feed, client


def advance(clock, seconds):
    clock.wall += seconds
    clock.ns += int(seconds * 1e9)


def reason(gate):
    gate.receive_mode(String(data='sensor:startup'))   # keep the Isaac heartbeat alive
    with gate.lock:
        return gate._check()


def test_clock_reversal_requests_ekf_reset_and_blocks_until_ack(rig):
    gate, clock, feed, client = reversed_clock(rig)
    assert len(client.futures) == 1
    feed()
    assert reason(gate) == 'waiting for EKF reset'
    assert not gate.begin()
    client.futures[0].finish()
    assert not gate.begin()          # fresh post-reset samples still required
    feed()
    assert gate.begin()


def test_ekf_reset_failure_blocks_and_retries(rig):
    gate, clock, feed, client = reversed_clock(rig)
    client.futures[0].finish(RuntimeError('boom'))
    feed()
    assert 'EKF reset failed' in reason(gate)
    assert len(client.futures) == 1  # retry waits for the back-off
    advance(clock, 1.1)
    feed()
    assert 'EKF reset failed' in reason(gate)
    assert len(client.futures) == 2
    client.futures[1].finish()
    feed()
    assert reason(gate) is None


def test_ekf_reset_timeout_and_missing_service_block_drive(rig):
    gate, clock, feed, client = reversed_clock(rig)
    advance(clock, 3.5)
    feed()
    assert reason(gate) == 'EKF reset timeout'
    client.futures[0].finish()       # late ack of an abandoned request is ignored
    assert reason(gate) == 'EKF reset timeout'
    assert not gate.begin()

    gate, clock, feed, client = reversed_clock(rig, ready=False)
    advance(clock, 3.5)
    feed()
    assert reason(gate) == 'EKF reset service unavailable'
    assert not client.futures
    assert not gate.begin()


def test_pre_reset_ekf_output_is_not_accepted_after_ack(rig):
    gate, clock, feed, client = reversed_clock(rig)
    client.futures[0].finish()
    clock.ns += 100_000_000
    gate.odom_not_before = clock.ns + 50_000_000
    feed()
    assert 'odometry/filtered' not in gate.samples


def test_ground_truth_gate_never_calls_ekf_reset(rig):
    gate, _, _, _ = rig(False)
    assert gate.reset_client is None


def test_escape_gate_requires_matching_fresh_monitored_command(rig):
    gate, clock, feed, _ = rig()
    gate.receive_mode(String(data='sensor:escape'))
    feed()
    assert gate.begin()
    gate.enable_escape_channel()
    gate.hold_for_escape()

    retreat = Twist()
    retreat.linear.x = -.1
    gate.publisher.reset_mock()
    gate.command(retreat)
    gate._escape_command(retreat)
    gate.publisher.publish.assert_not_called()

    gate.allow_escape_command(retreat)
    lateral = Twist()
    lateral.linear.y = .1
    gate._escape_command(lateral)
    gate.publisher.publish.assert_not_called()
    gate._escape_command(retreat)
    gate.publisher.publish.assert_called_once_with(retreat)

    clock.wall += .14
    gate.tick()
    gate.publisher.publish.assert_called_with(Twist())
    gate.publisher.reset_mock()
    gate._escape_command(retreat)
    gate.publisher.publish.assert_not_called()

    gate.finish_escape()
    gate.publisher.reset_mock()
    gate._escape_command(retreat)
    gate.publisher.publish.assert_not_called()
    gate.command(retreat)
    gate.publisher.publish.assert_called_once_with(retreat)


def test_escape_stop_revokes_lease_and_keeps_toolbox_out(rig):
    gate, _, feed, _ = rig()
    gate.receive_mode(String(data='sensor:escape'))
    feed()
    assert gate.begin()
    gate.hold_for_escape()
    retreat = Twist()
    retreat.linear.x = -.1
    gate.allow_escape_command(retreat)
    gate._escape_command(Twist())
    gate.publisher.reset_mock()
    gate._escape_command(retreat)
    gate.publisher.publish.assert_not_called()
    assert not gate.set_toolbox_drive(
        SimpleNamespace(data=True), SimpleNamespace(success=False)).success

    gate.allow_escape_command(retreat)
    gate.stop()
    assert gate.escape_lease is None
    with pytest.raises(RuntimeError, match='cannot authorize'):
        gate.allow_escape_command(retreat)


def test_escape_handoff_waits_for_old_goal_and_replacement_acceptance(monkeypatch):
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    from nav2_msgs.action import NavigateToPose

    from repair_navigation import local_escape

    monkeypatch.setattr(local_escape.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(local_escape, 'ActionClient', Mock())
    escape = local_escape.LocalEscape(Mock(), Mock(), Mock(), Mock(),
                                      Mock(), Mock(), Mock())
    escape.node.count_publishers.return_value = 1
    escape.node.get_clock().now().to_msg.return_value = Time(sec=1)
    escape.publisher.get_subscription_count.return_value = 1
    old, new = Mock(), Mock()
    old_result, new_result = old.get_result_async(), new.get_result_async()
    old_result.done.return_value = False
    new_result.done.side_effect = [False, True, True]
    new_result.result.return_value.status = GoalStatus.STATUS_SUCCEEDED
    old_submission, new_submission = Mock(), Mock()
    escape.nav.send_goal_async.side_effect = [old_submission, new_submission]
    escape._blocked = Mock(return_value=True)

    def wait(future, *_):
        if future is old_submission:
            return old
        escape.gate.hold_for_escape.assert_called_once()
        escape.gate.finish_escape.assert_not_called()
        old.cancel_goal_async.assert_called_once()
        if future is old_result:
            return SimpleNamespace(status=GoalStatus.STATUS_CANCELED)
        assert future is new_submission
        escape._resume.assert_called_once()
        escape._blocked.return_value = False
        return new

    escape.wait_result.side_effect = wait
    escape._resume = Mock(return_value=1.)
    escape.approach(SimpleNamespace(is_cancel_requested=False), NavigateToPose.Goal(), Mock())
    escape.gate.finish_escape.assert_called_once()
    assert escape.pending is None


@pytest.mark.parametrize('bounds', [None, [], [-.5, -.4, .80, .4], [-.5, -.4, float('nan'), .4]])
def test_escape_rejects_unverified_or_protruding_body(bounds):
    from repair_navigation.local_escape import require_protected_body

    with pytest.raises(ValueError, match='entire stowed robot'):
        require_protected_body(bounds)
    require_protected_body([-.52, -.42, .52, .42])


def test_vision_scales_only_after_drive_gate_accepts_command(rig):
    import numpy as np

    gate, clock, feed, _ = rig(vision=True)
    gate.receive_mode(String(data='sensor:startup'))
    feed()
    assert gate.begin()
    gate.vision_slowdown.sample = (clock.ns, clock.wall, np.array([[1.8, 0.0]]))
    normal = Twist()
    normal.linear.x = 0.4
    gate.command(normal)
    assert gate.publisher.publish.call_args.args[0].linear.x == pytest.approx(0.2)

    gate.hold_for_escape()
    escape = Twist()
    escape.linear.y = 0.1
    gate.publisher.reset_mock()
    gate._escape_command(escape)
    gate.publisher.publish.assert_not_called()
    gate.allow_escape_command(escape)
    gate._escape_command(escape)
    assert gate.publisher.publish.call_args.args[0].linear.y == pytest.approx(0.05)
    gate._escape_command(Twist())
    gate.publisher.publish.assert_called_with(Twist())
    assert gate.escape_lease is None
    gate.finish_escape()

    clock.wall += 0.4
    gate.command(normal)
    gate.publisher.publish.assert_called_with(Twist())
    assert gate.fault


def test_direct_drive_ready_requires_ownership_and_live_sensor_state(rig):
    from types import SimpleNamespace
    from std_msgs.msg import String

    gate, clock, feed, _ = rig()
    gate.receive_mode(String(data='sensor:startup'))
    feed()
    assert not gate.toolbox_drive_ready(None, SimpleNamespace()).success
    assert gate.set_toolbox_drive(SimpleNamespace(data=True), SimpleNamespace()).success
    assert gate.toolbox_drive_ready(None, SimpleNamespace()).success
    clock.wall += 0.4
    assert not gate.toolbox_drive_ready(None, SimpleNamespace()).success
    assert gate.toolbox_drive  # Health failure retains the exclusive lock for reconciliation.
