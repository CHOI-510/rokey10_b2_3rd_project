"""Execute RMF-approved trajectories through a namespaced FollowPath server."""

import json
import math
import time
from threading import Lock

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_common import names
from repair_interfaces.action import MoveTo
from repair_interfaces.msg import SystemStatus
from rmf_traffic_msgs.msg import ScheduleIdentity
from std_msgs.msg import String
from tf2_ros import TransformException

from .l2_path import PathInvalid, command_points, require_envelope

FRESH = 0.75
TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
SCHEDULE = '/rmf_traffic/schedule_startup'
KEYS = ('session', 'booking', 'robot', 'goal_uuid', 'schedule_id')


class L2Execution:
    def __init__(self, node, group, alignment, gate, path_action):
        self.node, self.alignment, self.gate = node, alignment, gate
        self.robot = node.get_namespace().strip('/')
        if not self.robot or '/' in self.robot or not node.get_parameter('use_sim_time').value:
            raise ValueError('L2 FollowPath requires a robot namespace and use_sim_time')
        self.lock = Lock()
        self.slot = Lock()
        self.grants = {}
        self.retired = set()
        self.session = None
        self.latest_sequence = 0
        self.schedule = None
        self.writers = None
        self.quarantined = False
        self.latest_revision = -1
        self.latest_end = -1
        self.control = (True, -math.inf)
        self.client = ActionClient(node, FollowPath, path_action, callback_group=group)
        node.create_subscription(String, 'l2_command', self.receive_command, 10, callback_group=group)
        node.create_subscription(SystemStatus, names.SYSTEM_STATUS, self.receive_control, 10, callback_group=group)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(ScheduleIdentity, SCHEDULE, self.receive_schedule, latched, callback_group=group)
        self.server = ActionServer(node, MoveTo, names.MOVE_TO, goal_callback=self.accept,
                                   execute_callback=self.execute, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=group)
        if path_action == 'follow_path':
            self.readiness = node.create_publisher(String, 'l2_live_ready', 10)
            node.create_timer(0.2, self.publish_live_readiness, callback_group=group,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))

    def publish_live_readiness(self):
        try:
            self.healthy()
            ready = self.client.server_is_ready()
        except (RuntimeError, ValueError):
            ready = False
        self.readiness.publish(String(data='ready' if ready else 'blocked'))

    def receive_schedule(self, msg):
        if not msg.node_uuid:
            return
        with self.lock:
            if self.schedule is not None and self.schedule != msg.node_uuid:
                self.quarantined = True
            self.schedule = msg.node_uuid

    def receive_control(self, msg):
        self.control = (msg.estop, time.monotonic())

    def receive_command(self, msg):
        try:
            data = json.loads(msg.data)
            if (type(data['version']) is not int or data['version'] != 1
                    or data['robot'] != self.robot
                    or any(not isinstance(data[k], str) or not data[k] for k in KEYS)):
                return
            token = data['goal_uuid']
            if len(token) != 32 or bytes.fromhex(token).hex() != token:
                return
            if data['kind'] not in ('authorize', 'revoke'):
                return
        except (TypeError, KeyError, ValueError):
            return
        publishers = self.node.get_publishers_info_by_topic(f'/{self.robot}/l2_command')
        if len(publishers) != 1:
            return
        writer = tuple(publishers[0].endpoint_gid)
        now = time.monotonic()
        with self.lock:
            if self.schedule != data['schedule_id'] or token in self.retired:
                return
            if self.writers is not None and writer != self.writers[1]:
                return
            expired = [key for key, value in self.grants.items() if now - value[2] > FRESH]
            for key in expired:
                self.grants.pop(key)
                self.retired.add(key)
            if token in self.retired:
                return
            previous = self.grants.get(token)
            if data['kind'] == 'revoke':
                if previous is None or all(previous[0][key] == data[key] for key in KEYS):
                    self.retired.add(token)
                    self.grants.pop(token, None)
            elif previous is None:
                self.grants[token] = data, now, now, writer
            elif previous[0] == data and previous[3] == writer:
                self.grants[token] = data, previous[1], now, writer

    def bind(self, token, goal):
        data, first, seen, writer = self.grants[token]
        now = self.node.get_clock().now().nanoseconds
        sequence = data['command_sequence']
        issued, expiry = data['issued_ros_ns'], data['start_by_ros_ns']
        identity = data['session'], data['participant']
        revision = data['set_revision']
        if (self.quarantined or writer != self.writers[1] or token in self.retired
                or time.monotonic() - first > 1.0 or time.monotonic() - seen > FRESH
                or type(issued) is not int or type(expiry) is not int
                or expiry - issued != 1_000_000_000 or not issued <= now <= expiry
                or any(type(data[key]) is not int or data[key] < 0 for key in (
                    'participant', 'plan', 'set_revision', 'itinerary_version', 'command_sequence'))
                or data['itinerary_version'] < revision or sequence <= self.latest_sequence
                or revision < self.latest_revision or self.session not in (None, identity)
                or tuple(data['target']) != (goal.x, goal.y, goal.yaw)):
            raise PathInvalid('Invalid or replayed itinerary authorization')
        points = command_points(data)
        if revision == self.latest_revision and points[-1][0] <= self.latest_end:
            raise PathInvalid('Itinerary segment already used')
        if (math.dist(points[-1][1:3], (goal.x, goal.y)) > 0.10
                or abs(math.remainder(points[-1][3] - goal.yaw, math.tau)) > 0.12):
            raise PathInvalid('Goal differs from approved endpoint')
        self.latest_revision = revision
        self.latest_end = points[-1][0]
        self.latest_sequence = sequence
        self.session = identity
        return data, points

    def accept(self, goal):
        if not all(map(math.isfinite, (goal.x, goal.y, goal.yaw))):
            return GoalResponse.REJECT
        # Delivery between the two topics and the action is not ordered. The
        # execution callback waits briefly for the correlated pair before moving.
        return GoalResponse.ACCEPT if self.slot.acquire(blocking=False) else GoalResponse.REJECT

    def healthy(self):
        if self.gate:
            self.gate.require_healthy()
        estop, received = self.control
        if estop or time.monotonic() - received > 1.25:
            raise PathInvalid('E-stop or stale control status')
        topics = (SCHEDULE, f'/{self.robot}/l2_command')
        endpoints = [self.node.get_publishers_info_by_topic(topic) for topic in topics]
        if self.quarantined or self.schedule is None or any(len(pubs) != 1 for pubs in endpoints):
            raise PathInvalid('Schedule or command writer lost/ambiguous')
        writers = tuple(tuple(pubs[0].endpoint_gid) for pubs in endpoints)
        if self.writers is not None and self.writers != writers:
            self.quarantined = True
            raise PathInvalid('Schedule or approval writer changed')
        self.writers = writers

    def pose(self):
        pose = tuple(self.alignment.estimated_pose())
        if not all(map(math.isfinite, pose)):
            raise PathInvalid('Non-finite TF pose')
        return pose

    def make_goal(self, start, end):
        goal = FollowPath.Goal()
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.node.get_clock().now().to_msg()
        for when, x, y, yaw in (start, end):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp.sec, pose.header.stamp.nanosec = divmod(when, 1_000_000_000)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.path.poses.append(pose)
        return goal

    def cancel_late_submission(self, future):
        # The Action server may accept after our acceptance/cancel deadlines.
        # This callback never frees the quarantined slot.
        try:
            handle = future.result()
            if handle.accepted:
                handle.cancel_goal_async()
        except Exception as error:
            self.node.get_logger().error(f'Late FollowPath cancellation failed: {error}')

    def terminal_and_stopped(self, submission, result_future):
        deadline = time.monotonic() + 3
        if self.gate:
            self.gate.stop()
        self.alignment.stop()
        while rclpy.ok() and time.monotonic() < deadline and not submission.done():
            time.sleep(0.025)
        if not submission.done():
            submission.add_done_callback(self.cancel_late_submission)
            return False
        handle = submission.result()
        if not handle.accepted:
            return self.confirm_stopped()
        if result_future is None:
            result_future = handle.get_result_async()
        if not result_future.done():
            handle.cancel_goal_async()
        while rclpy.ok() and time.monotonic() < deadline and not result_future.done():
            time.sleep(0.025)
        return (result_future.done() and result_future.result().status in TERMINAL
                and self.confirm_stopped())

    def confirm_stopped(self):
        start = time.monotonic()
        stable = None
        previous_clock = None
        while rclpy.ok() and time.monotonic() - start < 2.0:
            sample = self.alignment.odom
            if sample and sample[0] > start and time.monotonic() - sample[0] < 0.35:
                receipt, stamp, twist, _ = sample
                now = self.node.get_clock().now().nanoseconds
                try:
                    pose, tf_stamp = self.alignment.estimated_pose(with_stamp=True)
                except (RuntimeError, TransformException):
                    pose = None
                if previous_clock is not None and now < previous_clock:
                    return False
                previous_clock = now
                if (pose is not None and all(map(math.isfinite, pose)) and abs(stamp - now) <= 350_000_000
                        and math.hypot(twist.linear.x, twist.linear.y) < 0.03
                        and abs(twist.angular.z) < 0.06):
                    if stable is None or math.dist(pose, stable[2]) > 0.02:
                        stable = receipt, stamp, pose, tf_stamp
                    elif (receipt - stable[0] >= 0.20 and stamp - stable[1] >= 200_000_000
                          and tf_stamp - stable[3] >= 200_000_000):
                        return True
                else:
                    stable = None
            else:
                stable = None
            time.sleep(0.025)
        return False

    def execute(self, handle):
        goal = handle.request
        token = bytes(handle.goal_id.uuid).hex()
        submission = result_future = None
        safe_to_release = True
        drive_started = False
        try:
            deadline = time.monotonic() + 1.0
            while True:
                if handle.is_cancel_requested or time.monotonic() > deadline:
                    raise PathInvalid('No matching itinerary authorization before deadline')
                try:
                    self.healthy()
                    with self.lock:
                        data, points = self.bind(token, goal)
                    break
                except (PathInvalid, ValueError, TypeError, IndexError, KeyError):
                    time.sleep(0.025)
            self.node.get_logger().info(
                f'BOUND booking={data["booking"]} uuid={token} plan={data["plan"]} '
                f'set={data["set_revision"]} schedule={data["schedule_id"]}'
            )
            if self.gate and not self.gate.begin():
                raise PathInvalid('DriveGate refused L2 execution')
            if not self.client.server_is_ready():
                raise PathInvalid('FollowPath backend unavailable')
            clock, last_tick = self.node.get_clock().now().nanoseconds, time.monotonic()
            initial_clock = clock

            def check(start, end):
                nonlocal clock, last_tick
                if handle.is_cancel_requested:
                    raise PathInvalid('L2 goal canceled')
                self.healthy()
                with self.lock:
                    grant = self.grants.get(token)
                    if (grant is None or grant[0] != data or token in self.retired
                            or time.monotonic() - grant[2] > FRESH):
                        raise PathInvalid('Itinerary authorization revoked or lease expired')
                now = self.node.get_clock().now().nanoseconds
                if now < clock or time.monotonic() - last_tick > 0.35:
                    raise PathInvalid('ROS clock reset or stopped')
                if now > clock:
                    clock, last_tick = now, time.monotonic()
                sample = self.alignment.odom
                if (sample is None or time.monotonic() - sample[0] > 0.35
                        or abs(sample[1] - now) > 350_000_000):
                    raise PathInvalid('Filtered odometry stale')
                pose = self.pose()
                require_envelope(pose, start, end, clock)
                return pose

            while clock == initial_clock:
                check(points[0], points[min(1, len(points) - 1)])
                time.sleep(0.02)
            if len(points) == 1:
                if math.dist(self.pose()[:2], points[0][1:3]) > 0.10:
                    raise PathInvalid('Robot outside stationary waypoint')
                self.healthy()
            for start, end in zip(points, points[1:]):
                stationary_xy = math.dist(start[1:3], end[1:3]) <= 1e-6
                while check(start, end) is not None and clock < start[0]:
                    time.sleep(0.02)
                if stationary_xy and abs(math.remainder(end[3] - start[3], math.tau)) <= 0.03:
                    while check(start, end) is not None and clock < end[0]:
                        time.sleep(0.02)
                    continue
                if clock >= end[0]:
                    pose = self.pose()
                    if (stationary_xy and math.dist(pose[:2], end[1:3]) <= 0.10
                            and abs(math.remainder(pose[2] - end[3], math.tau)) <= 0.12):
                        continue
                    raise PathInvalid('Approved motion window already expired before its endpoint')
                drive_started = True
                submission = self.client.send_goal_async(self.make_goal(start, end))
                while not submission.done():
                    check(start, end)
                    if clock > end[0]:
                        raise PathInvalid('FollowPath acceptance timed out')
                    time.sleep(0.02)
                accepted = submission.result()
                if not accepted.accepted:
                    raise PathInvalid('FollowPath rejected')
                result_future = accepted.get_result_async()
                while not result_future.done():
                    check(start, end)
                    if clock > end[0] + 350_000_000:
                        raise PathInvalid('Approved segment end exceeded')
                    time.sleep(0.02)
                result = result_future.result()
                if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != FollowPath.Result.NONE:
                    raise PathInvalid('FollowPath failed')
                # The Action result and the final TF sample arrive independently.
                settle_deadline = time.monotonic() + 0.35
                while True:
                    pose = check(start, end)
                    if (clock >= end[0] and math.dist(pose[:2], end[1:3]) <= 0.10
                            and abs(math.remainder(pose[2] - end[3], math.tau)) <= 0.12):
                        break
                    if time.monotonic() >= settle_deadline and clock >= end[0]:
                        raise PathInvalid('FollowPath endpoint was not observed')
                    time.sleep(0.02)
                submission = result_future = None
            pose = check(points[-2] if len(points) > 1 else points[-1], points[-1])
            if abs(math.remainder(pose[2] - goal.yaw, math.tau)) > 0.12:
                raise PathInvalid('Final heading differs from the approved goal')
            handle.succeed()
            return MoveTo.Result(success=True)
        except (RuntimeError, TransformException, ValueError, TypeError, IndexError, KeyError) as error:
            self.node.get_logger().warning(str(error))
            if submission is not None:
                try:
                    safe_to_release = self.terminal_and_stopped(submission, result_future)
                except Exception as stop_error:
                    safe_to_release = False
                    self.node.get_logger().error(str(stop_error))
            elif drive_started:
                safe_to_release = self.confirm_stopped()
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return MoveTo.Result()
        finally:
            with self.lock:
                self.retired.add(token)
                self.grants.pop(token, None)
            if self.gate:
                self.gate.end()
            self.alignment.stop()
            if safe_to_release:
                self.slot.release()
            else:
                self.node.get_logger().error('L2 motion slot quarantined until restart')
