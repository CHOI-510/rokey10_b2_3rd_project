"""End-to-end ROS action tests with a scheduled Fake controller and injected faults."""

import json
import math
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_interfaces.action import MoveTo
from repair_interfaces.msg import SystemStatus
from repair_navigation.move_to_server import MoveToServer
from rmf_traffic_msgs.msg import ScheduleIdentity
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import SetBool
from unique_identifier_msgs.msg import UUID
from uuid import uuid4
from tf2_msgs.msg import TFMessage


def wait(predicate, label, seconds=5):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError(f'timeout: {label}')


def result(future):
    wait(future.done, 'ROS future')
    return future.result()


def stamp(message, ns):
    message.sec, message.nanosec = divmod(ns, 1_000_000_000)


def ns(message):
    return message.sec * 1_000_000_000 + message.nanosec


class Fixture(Node):
    def __init__(self, legacy=False):
        super().__init__('l2_fixture', namespace='/robot1', use_global_arguments=False)
        self.clock = 10_000_000_000
        self.xy = (0., 0.)
        self.pause_clock = self.pause_tf = self.estop = self.deviate = False
        self.grant = None
        self.sequence = 0
        self.yaw = 0.0
        self.uuid = 'test-schedule'
        self.published_uuid = None
        self.started = []
        self.stopped = []
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odometry/filtered', 10)
        self.status = self.create_publisher(SystemStatus, '/control/status', 10)
        lease = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.schedule = self.create_publisher(ScheduleIdentity, '/rmf_traffic/schedule_startup', lease)
        self.approval = self.create_publisher(String, 'l2_command', 10)
        group = ReentrantCallbackGroup()
        self.drive = ActionServer(self, FollowPath, 'l2_follow_path_fake', execute_callback=self.follow,
                                  cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.nav_started = self.nav_canceled = False
        if legacy:
            self.nav = ActionServer(self, NavigateToPose, 'navigate_to_pose',
                                    execute_callback=self.navigate, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                    callback_group=group)
        self.legacy = ActionClient(self, MoveTo, 'move_to', callback_group=group)
        self.tick_time = time.monotonic()
        self.create_timer(0.02, self.tick, callback_group=group)

    def tick(self):
        now = time.monotonic()
        if not self.pause_clock:
            self.clock += int((now - self.tick_time) * 1e9)
        self.tick_time = now
        clock = Clock()
        stamp(clock.clock, self.clock)
        self.clock_pub.publish(clock)
        if self.published_uuid != self.uuid:
            self.schedule.publish(ScheduleIdentity(node_uuid=self.uuid))
            self.published_uuid = self.uuid
        self.status.publish(SystemStatus(estop=self.estop))
        if self.grant:
            self.approval.publish(String(data=json.dumps(self.grant)))
        if not self.pause_tf:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
            stamp(tf.header.stamp, self.clock)
            tf.transform.translation.x, tf.transform.translation.y = self.xy
            tf.transform.rotation.w = 1.
            self.tf_pub.publish(TFMessage(transforms=[tf]))
        odom = Odometry()
        stamp(odom.header.stamp, self.clock)
        odom.pose.pose.orientation.w = 1.
        self.odom_pub.publish(odom)

    def navigate(self, handle):
        self.nav_started = True
        while rclpy.ok() and not handle.is_cancel_requested:
            time.sleep(0.02)
        self.nav_canceled = True
        handle.canceled()
        return NavigateToPose.Result()

    def follow(self, handle):
        return follow_path(self, handle)

    def command(self, revision, target, delay=0.20, duration=0.75, waiting=False, *,
                approve=True, expired=False, token=None, **overrides):
        issued = self.clock - (2_000_000_000 if expired else 0)
        now = self.clock + round(delay * 1e9)
        points = [(now, *self.xy, 0.)]
        if waiting:
            now += 300_000_000
            points.append((now, *self.xy, 0.))
        points.append((now + round(duration * 1e9), *target, 0.))
        self.sequence += 1
        self.token = token or uuid4()
        self.grant = dict(version=1, kind='authorize', session='test-session',
                          goal_uuid=self.token.hex, booking='booking-1', robot='robot1',
                          schedule_id='test-schedule', participant=17, plan=revision,
                          set_revision=revision, itinerary_version=revision,
                          command_sequence=self.sequence, map='L1', target=[*target, 0.],
                          issued_ros_ns=issued, start_by_ros_ns=issued + 1_000_000_000,
                          waypoints=[dict(ros_ns=t, pose=[x, y, yaw]) for t, x, y, yaw in points]
                          ) if approve else None
        if self.grant:
            self.grant.update(overrides)
        sent = self.legacy.send_goal_async(MoveTo.Goal(x=target[0], y=target[1], yaw=0.),
                                           goal_uuid=UUID(uuid=list(self.token.bytes)))
        return result(sent), now


def run(test):
    assert test.legacy.wait_for_server(timeout_sec=5)
    wait(lambda: test.approval.get_subscription_count() == 1, 'command subscription')
    time.sleep(0.5)
    for revision, options in ((1, dict(approve=False)), (2, dict(schedule_id='wrong')),
                              (3, dict(robot='wrong')), (4, dict(expired=True))):
        handle, _ = test.command(revision, (1., 0.), **options)
        assert handle.accepted and result(handle.get_result_async()).status == GoalStatus.STATUS_ABORTED
    assert not test.started
    print(json.dumps({'case': 'unauthorized_wrong_identity_or_expired', 'follow_goals': len(test.started)}),
          flush=True)

    handle, depart = test.command(5, (1., 0.), waiting=True)
    assert result(handle.get_result_async()).result.success
    assert len(test.started) == 1 and test.started[-1][0] >= depart
    print(json.dumps({'case': 'scheduled_wait', 'departure_lag_sim_s': (test.started[-1][0] - depart) / 1e9}),
          flush=True)
    duplicate = test.token
    handle, _ = test.command(5, (2., 0.), token=duplicate)
    assert not handle.accepted or result(handle.get_result_async()).status == GoalStatus.STATUS_ABORTED
    print(json.dumps({'case': 'duplicate_uuid', 'new_follow_goals': len(test.started) - 1}), flush=True)
    assert len(test.started) == 1

    handle, _ = test.command(6, (2., 0.), duration=2.0)
    wait(lambda: len(test.started) == 2, 'old path running')
    replacement, _ = test.command(7, (0.5, 0.))
    assert not replacement.accepted
    result(handle.cancel_goal_async())
    assert result(handle.get_result_async()).status == GoalStatus.STATUS_CANCELED
    stopped = test.stopped[-1]
    replacement, _ = test.command(8, (0.5, 0.))
    assert result(replacement.get_result_async()).result.success
    assert (test.started[-1][0] - stopped) / 1e9 >= 0.2
    print(json.dumps({'case': 'replacement', 'stop_to_next_sim_s': (test.started[-1][0] - stopped) / 1e9}), flush=True)
    count = len(test.started)
    old, _ = test.command(6, (1., 0.))
    assert result(old.get_result_async()).status == GoalStatus.STATUS_ABORTED
    assert len(test.started) == count
    print(json.dumps({'case': 'old_revision', 'new_follow_goals': len(test.started) - count}), flush=True)

    for revision, fault in enumerate(('client_cancel', 'deviate', 'pause_tf', 'pause_clock', 'estop',
                                       'approval_lost', 'schedule'), start=9):
        active, _ = test.command(revision, (test.xy[0] + 1., test.xy[1]), duration=2.0)
        before = len(test.stopped)
        expected = len(test.started) + 1
        wait(lambda: len(test.started) >= expected, fault + ' active')
        if fault == 'client_cancel':
            result(active.cancel_goal_async())
        elif fault == 'approval_lost':
            test.grant = None
        elif fault == 'schedule':
            test.uuid = 'replacement-schedule'
        else:
            setattr(test, fault, True)
        wait(lambda: len(test.stopped) > before, fault + ' canceled inner action', 3)
        if fault not in ('client_cancel', 'approval_lost', 'schedule'):
            setattr(test, fault, False)
        terminal = result(active.get_result_async())
        expected_status = GoalStatus.STATUS_CANCELED if fault == 'client_cancel' else GoalStatus.STATUS_ABORTED
        assert terminal.status == expected_status, (fault, terminal.status)
        stationary = test.xy
        time.sleep(0.10)
        assert math.dist(stationary, test.xy) == 0
        print(json.dumps({'case': fault, 'follow_cancel_confirmed': True,
                          'post_terminal_drift_m': math.dist(stationary, test.xy)}), flush=True)


def legacy_run(test):
    assert test.legacy.wait_for_server(timeout_sec=5)
    handle = result(test.legacy.send_goal_async(MoveTo.Goal(x=1.0)))
    assert handle.accepted
    wait(lambda: test.nav_started, 'default MoveTo forwarded to NavigateToPose')
    result(handle.cancel_goal_async())
    assert result(handle.get_result_async()).status == GoalStatus.STATUS_CANCELED
    wait(lambda: test.nav_canceled, 'default Nav2 cancellation')
    assert not test.started
    print(json.dumps({'case': 'default_move_to_cancel', 'follow_goals': 0}), flush=True)


def follow_path(fixture, handle):
    path = handle.request.path
    a, b = path.poses
    start, end = ns(a.header.stamp), ns(b.header.stamp)
    initial = (a.pose.position.x, a.pose.position.y)
    target = (b.pose.position.x, b.pose.position.y)
    yaw_a, yaw_b = (2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w) for p in (a, b))
    accepted_at = fixture.clock
    if accepted_at > start:
        initial, yaw_a = fixture.xy, fixture.yaw
    fixture.started.append((accepted_at, start, initial, target))
    fixture.get_logger().info(f'FOLLOW_START ros_ns={accepted_at} start_ns={start} end_ns={end}')
    motion_start = max(start, accepted_at)
    while rclpy.ok():
        if handle.is_cancel_requested:
            fixture.stopped.append(fixture.clock)
            fixture.get_logger().info(f'FOLLOW_CANCELED ros_ns={fixture.clock}')
            if getattr(fixture, 'cancel_delay', 0):
                time.sleep(fixture.cancel_delay)
            handle.canceled()
            return FollowPath.Result()
        if motion_start >= end:
            handle.abort()
            return FollowPath.Result()
        fraction = max(0., min(1., (fixture.clock - motion_start) / (end - motion_start)))
        x, y = (u + fraction * (v - u) for u, v in zip(initial, target))
        fixture.xy = (x, y + (0.3 if fixture.deviate else 0.))
        fixture.yaw = yaw_a + fraction * math.remainder(yaw_b - yaw_a, math.tau)
        if fraction == 1:
            fixture.get_logger().info(f'FOLLOW_SUCCEEDED ros_ns={fixture.clock}')
            handle.succeed()
            return FollowPath.Result()
        time.sleep(0.01)
    return FollowPath.Result()


class ScheduleFake(Node):
    """Fake FollowPath and sensors. The real navigation node owns MoveTo."""

    def __init__(self):
        super().__init__('l2_schedule_fake')
        x, y, self.yaw = self.declare_parameter('initial_pose', [0., 0., 0.]).value
        self.xy = (x, y)
        self.deviate = self.pause_tf = False
        self.started, self.stopped = [], []
        self.previous = None
        self.cancel_delay = self.declare_parameter('cancel_terminal_delay', 0.0).value
        self.tf_pub = self.create_publisher(TFMessage, 'tf', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.localization = self.create_publisher(PoseWithCovarianceStamped, 'amcl_pose', latched)
        self.odom_pub = self.create_publisher(Odometry, 'odometry/filtered', 10)
        self.status = self.create_publisher(SystemStatus, '/control/status', 10)
        group = ReentrantCallbackGroup()
        self.drive = ActionServer(self, FollowPath, 'l2_follow_path_fake',
                                  execute_callback=lambda handle: follow_path(self, handle),
                                  cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.create_timer(0.025, self.publish)
        self.create_service(SetBool, 'qa_deviate_itinerary', self.set_deviation)
        self.create_service(SetBool, 'qa_pause_tf', self.set_tf_pause)

    @property
    def clock(self):
        return self.get_clock().now().nanoseconds

    def set_deviation(self, request, response):
        self.deviate = request.data
        response.success = True
        return response

    def set_tf_pause(self, request, response):
        self.pause_tf = request.data
        response.success = True
        return response

    def publish(self):
        if self.get_namespace() == '/robot1':
            self.status.publish(SystemStatus(estop=False))
        now = self.clock
        tf = TransformStamped(child_frame_id='base_link')
        tf.header.frame_id = 'map'
        stamp(tf.header.stamp, now)
        tf.transform.translation.x, tf.transform.translation.y = self.xy
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        if not self.pause_tf:
            self.tf_pub.publish(TFMessage(transforms=[tf]))
        odom = Odometry(header=tf.header, child_frame_id='base_link')
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.xy
        odom.pose.pose.orientation = tf.transform.rotation
        if self.previous and now > self.previous[0]:
            elapsed = (now - self.previous[0]) / 1e9
            odom.twist.twist.linear.x = math.dist(self.xy, self.previous[1]) / elapsed
            odom.twist.twist.angular.z = math.remainder(self.yaw - self.previous[2], math.tau) / elapsed
        if self.previous is None:
            self.localization.publish(PoseWithCovarianceStamped(header=tf.header))
        self.previous = now, self.xy, self.yaw
        self.odom_pub.publish(odom)


def schedule_main():
    rclpy.init(args=[arg for arg in sys.argv[1:] if arg != '--schedule-fake'])
    node = ScheduleFake()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    legacy = '--legacy' in sys.argv
    rclpy.init(args=['--ros-args', '-r', '__ns:=/robot1', '-p', 'use_sim_time:=true',
                      '-p', f'l2_fake_execution:={str(not legacy).lower()}'])
    fixture = Fixture(legacy)
    server = MoveToServer()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(fixture)
    executor.add_node(server)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        (legacy_run if legacy else run)(fixture)
    finally:
        rclpy.try_shutdown()
        spin.join()
        executor.shutdown()
        server.destroy_node()
        fixture.destroy_node()


if __name__ == '__main__':
    (schedule_main if '--schedule-fake' in sys.argv else main)()
