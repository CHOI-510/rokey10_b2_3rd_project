"""Exclusive relay after Collision Monitor, with a latched sensor-goal fault."""

import math
import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_ros import TransformException

from repair_common.config_loader import load_timing


# Initial wall-time limit for loss of the Collision Monitor output stream.
# Single-PC Isaac Sim GUI + 240Hz physics + Nav2 MPPI runs slower than 1.0x real-time,
# so allow up to 2.5s wall time before tripping a command-stream stall fault.
MONITORED_COMMAND_TIMEOUT_SEC = 2.5
# Wait between EKF reset retries after a failed or timed-out request.
EKF_RESET_RETRY_SEC = 1.0


def vector(value):
    return value.x, value.y, value.z


def quaternion(value):
    return (*vector(value), value.w)


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class DriveGate:
    def __init__(self, node, buffer, sensor):
        self.node = node
        self.buffer = buffer
        self.sensor = sensor
        self.expected_mode = 'sensor' if sensor else 'ground_truth'
        self.timeout = node.declare_parameter('sensor_freshness_sec', 0.35).value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('sensor_freshness_sec must be finite and positive')
        fresh_cfg = load_timing().get('sensor_freshness_s', {})
        self.timeout = max(self.timeout, float(fresh_cfg.get('tf_age_s', self.timeout)))
        timing_wall = float(fresh_cfg.get('wall_age_s', self.timeout))
        self.clock_skew = float(fresh_cfg.get('clock_skew_s', 0.05))
        self.wall_timeout = max(
            self.timeout,
            float(node.declare_parameter('wall_freshness_sec', timing_wall).value),
        )
        self.require_mode = node.declare_parameter('require_sim_mode', True).value or sensor
        self.wheels = tuple(node.declare_parameter('sensor_wheel_names', ['']).value)
        self.reset_timeout = node.declare_parameter('ekf_reset_timeout_sec', 3.0).value
        if not math.isfinite(self.reset_timeout) or self.reset_timeout <= 0:
            raise ValueError('ekf_reset_timeout_sec must be finite and positive')
        # Reentrant: a future that completes early runs its callback in the caller.
        self.lock = threading.RLock()
        self.samples = {}
        self.stamps = {}
        self.mode = None
        self.last_clock = None
        self.clock_advanced = 0.0
        # EKF recovery after a simulation clock reversal (sensor mode only).
        self.reset_client = node.create_client(Empty, 'reset') if sensor else None
        self.reset_needed = False
        self.reset_since = 0.0
        self.reset_future = None
        self.reset_sent = 0.0
        self.reset_retry = 0.0
        self.reset_failure = None
        self.odom_not_before = 0
        self.active = False
        self.escape_held = False
        self.escape_lease = None
        self.toolbox_drive = False
        self.stock_retreat = False
        self.fault = None
        self.last_reason = None
        self.last_motion_command = None
        self.vision_slowdown = None
        if node.declare_parameter('vision_slowdown', False).value:
            from .vision_slowdown import VisionSlowdown
            self.vision_slowdown = VisionSlowdown(node, buffer)
        self.publisher = node.create_publisher(Twist, 'cmd_vel', 1)
        node.create_subscription(Twist, 'cmd_vel_monitored', self.command, 1)
        node.create_subscription(String, 'drive_mode', self.receive_mode, 1)
        if sensor:
            node.create_subscription(Imu, 'imu', self.imu, qos_profile_sensor_data)
            node.create_subscription(JointState, 'wheel_states', self.joints, qos_profile_sensor_data)
            node.create_subscription(Odometry, 'odometry/filtered', self.odom, qos_profile_sensor_data)
        # A stalled simulation clock must not stall the watchdog.
        self.timer = node.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        node.create_service(Trigger, '~/drive_ready', self.ready)
        node.create_service(SetBool, '~/toolbox_drive', self.set_toolbox_drive)
        node.create_service(Trigger, '~/toolbox_drive_ready', self.toolbox_drive_ready)

    def enable_stock_retreat(self):
        self.node.create_service(SetBool, '~/stock_retreat', self.set_stock_retreat)
        self.node.create_service(Trigger, '~/stock_retreat_ready', self.stock_retreat_ready)
        self.node.create_subscription(Twist, 'cmd_vel_stock_monitored', self.stock_command, 1)

    def set_stock_retreat(self, request, response):
        with self.lock:
            if request.data and (not self.toolbox_drive or self.active or self.stock_retreat or self._check()
                                 or self.node.count_publishers('cmd_vel_stock_monitored') != 1):
                response.message = 'stock retreat drive unavailable'
                return response
            self.stock_retreat = request.data
            self.last_motion_command = None
            self.publisher.publish(Twist())
            response.success = True
            return response

    def stock_retreat_ready(self, _request, response):
        with self.lock:
            response.success = bool(self.stock_retreat and self.toolbox_drive and not self.active
                                    and not self._check()
                                    and self.node.count_publishers('cmd_vel_stock_monitored') == 1)
            return response

    def stock_command(self, msg):
        with self.lock:
            if (not self.stock_retreat or not self.toolbox_drive or self.active or self._check()
                    or self.node.count_publishers('cmd_vel_stock_monitored') != 1):
                return
            vx = msg.linear.x
            if not -0.30 <= vx <= 0.0 or any((msg.linear.y, msg.linear.z, *vector(msg.angular))):
                self.stock_retreat = False
                self._trip('invalid stock retreat command')
                return
            self.last_motion_command = time.monotonic() if vx else None
            self.publisher.publish(self.vision_slowdown.apply(msg) if self.vision_slowdown else msg)

    def set_toolbox_drive(self, request, response):
        with self.lock:
            if request.data and (self.active or self.toolbox_drive or self._check()):
                response.message = 'drive unavailable'
                return response
            self.publisher.publish(Twist())
            self.last_motion_command = None
            self.toolbox_drive = request.data
            self.stock_retreat = False
            response.success = True
            return response

    def toolbox_drive_ready(self, _request, response):
        with self.lock:
            reason = self._check() if self.toolbox_drive else 'toolbox drive is not owned'
            response.success = not reason and not self.active
            response.message = reason or ('Drive goal active' if self.active else 'toolbox drive ready')
            return response

    def ready(self, _request, response):
        with self.lock:
            reason = ('toolbox approach owns drive' if self.toolbox_drive else self.fault or self._reason())
            if not reason and not self.sensor:
                try:
                    transform = self.buffer.lookup_transform('map', 'base_link', Time())
                    now, _ = self._clock()
                    if not self._fresh(stamp_ns(transform.header.stamp), now):
                        reason = 'map <- base_link TF stale'
                except TransformException:
                    reason = 'localization TF unavailable'
            response.success = not reason and not self.active
            response.message = reason or ('Drive goal active' if self.active else 'Drive Gate ready')
            return response

    def receive_mode(self, msg):
        with self.lock:
            wall = time.monotonic()
            heartbeat_timeout = max(1.0, self.wall_timeout) if self.sensor else 3.0
            if self.mode is not None and (msg.data != self.mode[0] or wall - self.mode[1] > heartbeat_timeout):
                self.samples.clear()
                self.stamps.clear()
                self._trip('Isaac drive_mode session changed or expired')
            if self.mode is None:
                self.samples.clear()
                self.stamps.clear()
            self.mode = (msg.data, wall)
            self._check()

    def imu(self, msg):
        valid = bool(msg.header.frame_id) and all(map(math.isfinite, (
            *vector(msg.angular_velocity), *vector(msg.linear_acceleration),
            *msg.angular_velocity_covariance, *msg.linear_acceleration_covariance)))
        self.sample('imu', msg, valid)

    def joints(self, msg):
        valid = (len(msg.name) == len(msg.velocity) and len(set(msg.name)) == len(msg.name)
                 and set(self.wheels) <= set(msg.name)
                 and len(msg.position) in (0, len(msg.name))
                 and all(map(math.isfinite, (*msg.velocity, *msg.position))))
        self.sample('wheel_states', msg, valid)

    def odom(self, msg):
        pose, twist = msg.pose.pose, msg.twist.twist
        orientation = quaternion(pose.orientation)
        valid = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                 and all(map(math.isfinite, (*vector(pose.position), *orientation,
                                             *vector(twist.linear), *vector(twist.angular),
                                             *msg.pose.covariance, *msg.twist.covariance)))
                 and any(orientation))
        self.sample('odometry/filtered', msg, valid)

    def sample(self, source, msg, valid):
        with self.lock:
            now, wall = self._clock()
            stamp = stamp_ns(msg.header.stamp)
            previous = self.samples.get(source)
            if previous is not None and wall - previous[1] > self.wall_timeout:
                self._trip(f'{source} reception gap')
            if source == 'odometry/filtered' and 0 < stamp < self.odom_not_before:
                return  # output produced before the EKF reset completed
            if not valid or not self._fresh(stamp, now) or stamp <= self.stamps.get(source, 0):
                self.samples.pop(source, None)
                self._trip(f'invalid {source} data or timestamp')
            else:
                self.stamps[source] = stamp
                self.samples[source] = (stamp, wall, msg.header.frame_id)

    def _clock(self):
        now = self.node.get_clock().now().nanoseconds
        wall = time.monotonic()
        if self.last_clock is not None and now < self.last_clock:
            self.samples.clear()
            self.stamps.clear()
            self._trip('simulation clock reset')
            if self.sensor:
                self._require_ekf_reset(wall)
        if now != self.last_clock:
            self.clock_advanced = wall
        self.last_clock = now
        return now, wall

    def _require_ekf_reset(self, wall):
        self.reset_needed = True
        self.reset_since = wall
        self.reset_future = None
        self.reset_retry = 0.0
        self.reset_failure = None
        self.odom_not_before = 0
        self.node.get_logger().warning('Simulation clock reversed: requesting EKF reset')

    def _ekf_reset_reason(self, wall):
        """Drive stays blocked until the EKF acknowledges a reset."""
        if not self.reset_needed:
            return None
        if self.reset_future is not None and wall - self.reset_sent > self.reset_timeout:
            self.reset_failure = 'EKF reset timeout'
            self.reset_future = None
            self.reset_retry = wall + EKF_RESET_RETRY_SEC
        if self.reset_future is None and wall >= self.reset_retry:
            if self.reset_client.service_is_ready():
                future = self.reset_client.call_async(Empty.Request())
                self.reset_future, self.reset_sent = future, wall
                future.add_done_callback(self._ekf_reset_done)
            elif wall - self.reset_since > self.reset_timeout:
                self.reset_failure = 'EKF reset service unavailable'
                self.reset_retry = wall + EKF_RESET_RETRY_SEC
        return self.reset_failure or 'waiting for EKF reset'

    def _ekf_reset_done(self, future):
        with self.lock:
            if future is not self.reset_future:
                return  # superseded by a newer clock reversal or a timeout
            self.reset_future = None
            try:
                future.result()
            except Exception as error:  # noqa: BLE001 - any failure keeps drive blocked
                self.reset_failure = f'EKF reset failed: {error}'
                self.reset_retry = time.monotonic() + EKF_RESET_RETRY_SEC
                return
            self.reset_needed = False
            self.reset_failure = None
            self.samples.clear()
            self.stamps.clear()
            self.odom_not_before = self.node.get_clock().now().nanoseconds
            self.node.get_logger().info('EKF reset acknowledged; waiting for fresh sensor data')

    def _fresh(self, stamp, now):
        return stamp > 0 and -self.clock_skew <= (now - stamp) / 1e9 <= self.timeout

    def _reason(self):
        now, wall = self._clock()
        if self.mode is None:
            if self.require_mode:
                return 'waiting for Isaac drive_mode'
        elif self.node.count_publishers('drive_mode') > 1:
            return 'multiple Isaac drive_mode publishers detected'
        elif (actual := self.mode[0].partition(':')[0]) != self.expected_mode:
            return f'Isaac drive_mode={actual}, ROS expects {self.expected_mode}'
        elif wall - self.mode[1] > (max(1.0, self.wall_timeout) if self.sensor else 3.0):
            return 'Isaac drive_mode heartbeat expired'
        if self.node.count_publishers('cmd_vel') > 1:
            return 'multiple final cmd_vel publishers detected'
        if not self.sensor:
            return None
        if now <= 0 or wall - self.clock_advanced > self.wall_timeout:
            return 'simulation clock unavailable or stalled'
        if reason := self._ekf_reset_reason(wall):
            return reason
        for source in ('imu', 'wheel_states', 'odometry/filtered'):
            sample = self.samples.get(source)
            if sample is None or not self._fresh(sample[0], now) or wall - sample[1] > self.wall_timeout:
                return f'{source} missing or stale'
        try:
            for target, source in (('map', 'base_link'), ('base_link', self.samples['imu'][2])):
                if target == source:
                    continue
                transform = self.buffer.lookup_transform(target, source, Time())
                tf = transform.transform
                rotation = quaternion(tf.rotation)
                if not all(map(math.isfinite, (*vector(tf.translation), *rotation))) or not any(rotation):
                    return f'invalid TF {target} <- {source}'
                if target == 'map' and not self._fresh(stamp_ns(transform.header.stamp), now):
                    return 'map <- base_link TF stale'
        except TransformException:
            return 'localization or IMU TF unavailable'
        return None

    def _trip(self, reason):
        self.last_motion_command = None
        self.escape_lease = None
        if self.active and self.fault is None:
            self.fault = reason
        self.publisher.publish(Twist())

    def _check(self):
        reason = self._reason()
        if (not reason and self.last_motion_command is not None
                and time.monotonic() - self.last_motion_command >
                (self.wall_timeout if self.sensor or self.stock_retreat else MONITORED_COMMAND_TIMEOUT_SEC)):
            reason = 'Collision Monitor command stream expired'
        if reason != self.last_reason:
            if reason:
                self.node.get_logger().warning(f'Drive blocked: {reason}')
            self.last_reason = reason
        if reason or self.fault:
            self.stock_retreat = False
            self._trip(reason or self.fault)
        return self.fault or reason

    def begin(self):
        with self.lock:
            if self.toolbox_drive or self._check():
                return False
            self.active = True
            return True

    def require_healthy(self):
        with self.lock:
            if reason := self._check():
                raise RuntimeError(f'Drive blocked: {reason}')

    def stop(self):
        with self.lock:
            self._trip('MoveTo ending')

    def end(self):
        with self.lock:
            self.active = False
            self.fault = None
            self.last_motion_command = None
            self.escape_held = False
            self.escape_lease = None
            self.publisher.publish(Twist())

    def command(self, msg):
        with self.lock:
            if self.escape_held:
                return
            self._forward(msg)

    def enable_escape_channel(self):
        self.node.create_subscription(Twist, 'cmd_vel_escape_monitored', self._escape_command, 1)

    def hold_motion(self):
        with self.lock:
            self.last_motion_command = None
            self.publisher.publish(Twist())

    def hold_for_escape(self):
        with self.lock:
            self.escape_held = True
            self.escape_lease = None
            self.last_motion_command = None
            self.publisher.publish(Twist())

    def allow_escape_command(self, msg):
        with self.lock:
            if not self.escape_held or not self.active or self.toolbox_drive or self._check():
                raise RuntimeError('Drive Gate cannot authorize local escape')
            self.escape_lease = (time.monotonic() + .13, msg)

    def finish_escape(self):
        with self.lock:
            self.escape_lease = None
            self.escape_held = False
            self.last_motion_command = None
            self.publisher.publish(Twist())

    def _escape_command(self, msg):
        with self.lock:
            if not self.escape_held:
                return
            lease = self.escape_lease
            if msg == Twist():
                self.escape_lease = None
                self._forward(msg)
            elif lease is not None and time.monotonic() < lease[0] and msg == lease[1]:
                self._forward(msg)

    def _forward(self, msg):
        if self.toolbox_drive or self._check() or (self.sensor and not self.active):
            return
        motion = (*vector(msg.linear), *vector(msg.angular))
        if not all(map(math.isfinite, motion)):
            self._trip('invalid velocity command')
            return
        self.last_motion_command = time.monotonic() if any(motion) else None
        self.publisher.publish(self.vision_slowdown.apply(msg) if self.vision_slowdown else msg)

    def tick(self):
        with self.lock:
            if (self.escape_held and self.escape_lease is not None
                    and time.monotonic() >= self.escape_lease[0]):
                self.escape_lease = None
                self.last_motion_command = None
                self.publisher.publish(Twist())
            self._check()
