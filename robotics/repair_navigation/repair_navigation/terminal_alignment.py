"""Ridgeback terminal pose correction after successful Nav2 navigation."""

import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from repair_common.config_loader import load_timing


POSITION_TOLERANCE_M = .10
HEADING_TOLERANCE_RAD = math.radians(3.)
STOP_HOLD_NS = 1_000_000_000
MAX_SAMPLE_AGE_NS = 350_000_000
STOP_DRIFT_M = .01
STOP_DRIFT_RAD = math.radians(1.)
# Same instantaneous ceilings as the Nav2 StoppedGoalChecker. Terminal
# alignment also requires a full second without measurable odometry drift.
STOP_SPEED_LIMIT_MPS = .03
STOP_TURN_LIMIT_RADPS = .06


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TerminalAlignment:
    def __init__(self, node):
        self.node = node
        self.odom = None
        self.refine = node.declare_parameter("scan_refine", False).value
        self.scan_reference_surface = node.declare_parameter(
            "scan_reference_surface_xyxy", Parameter.Type.DOUBLE_ARRAY).value
        self.boundary_inset_m = node.declare_parameter("scan_boundary_inset_m", 0.0).value
        self.terminal_timeout_sim = node.declare_parameter("terminal_timeout_sim_sec", 0.0).value
        self.scans = deque(maxlen=6)
        self.refiner = None
        self.scan_solution = None
        self._timing_cache = None
        if self.refine:
            node.create_subscription(LaserScan, "scan", self.receive_scan, qos_profile_sensor_data)
            node.create_subscription(
                OccupancyGrid, "map", self.receive_map,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        # Commands use the same smoother and collision monitor as the Nav2 controller.
        self.publisher = node.create_publisher(Twist, "cmd_vel_nav", 10)
        node.create_subscription(
            Odometry, "odometry/filtered", self.receive_odom, qos_profile_sensor_data,
        )
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)

    def stop(self):
        self.publisher.publish(Twist())

    def receive_odom(self, msg):
        pose = msg.pose.pose
        self.odom = (time.monotonic(), Time.from_msg(msg.header.stamp).nanoseconds,
                     msg.twist.twist, (pose.position.x, pose.position.y, yaw(pose.orientation)))

    def receive_scan(self, msg):
        self.scans.append((time.monotonic(), msg))

    def receive_map(self, msg):
        from .scan_refinement import ScanRefinement

        try:
            self.refiner = ScanRefinement(msg, self.scan_reference_surface, boundary_inset_m=self.boundary_inset_m)
        except ValueError as error:
            self.refiner = None
            self.node.get_logger().warning(str(error))
        self.scan_solution = None

    def _limits(self):
        cached = getattr(self, '_timing_cache', None)
        if cached is None:
            timing = load_timing()
            fresh = timing['sensor_freshness_s']
            cached = (
                float(fresh['tf_age_s']),
                float(fresh['scan_age_s']),
                float(timing['move_to']['wait_stop_s']),
            )
            self._timing_cache = cached
        return cached

    def _wall_limit(self) -> float:
        cached = getattr(self, '_wall_limit_cache', None)
        if cached is None:
            fresh = load_timing()['sensor_freshness_s']
            cached = max(float(fresh['scan_age_s']), float(fresh.get('wall_age_s', fresh['scan_age_s'])))
            self._wall_limit_cache = cached
        return cached

    def estimated_pose(self, refine: bool = True):
        def vector(transform):
            return np.array((transform.translation.x, transform.translation.y, yaw(transform.rotation)))

        tf_age_s, scan_age_s, _ = self._limits()
        latest_tf = self.buffer.lookup_transform("map", "base_link", Time())
        stamp = Time.from_msg(latest_tf.header.stamp).nanoseconds
        if abs(self.node.get_clock().now().nanoseconds - stamp) > int(tf_age_s * 1e9):
            raise RuntimeError("Terminal pose TF is stale")
        latest = vector(latest_tf.transform)
        if not (self.refine and refine):
            return latest
        from .scan_refinement import rotation

        tf_time = Time.from_msg(latest_tf.header.stamp).nanoseconds
        scan = next((sample for sample in reversed(tuple(self.scans))
                     if Time.from_msg(sample[1].header.stamp).nanoseconds <= tf_time), None)
        refiner = self.refiner
        wall_age_s = self._wall_limit()
        if scan is None or refiner is None or time.monotonic()-scan[0] > wall_age_s:
            raise RuntimeError("No fresh scan or static map for terminal registration")
        if self.scan_solution is None or self.scan_solution[0] != scan[0]:
            when = Time.from_msg(scan[1].header.stamp)
            seed = vector(self.buffer.lookup_transform("map", "base_link", when).transform)
            mount = vector(self.buffer.lookup_transform(
                "base_link", scan[1].header.frame_id, Time()).transform)
            fit = refiner.fit(scan[1], seed, mount)
            self.scan_solution = scan[0], seed, fit
        _, seed, fit = self.scan_solution
        return np.r_[fit[:2] + rotation(fit[2]-seed[2]) @ (latest[:2]-seed[:2]),
                    fit[2]+latest[2]-seed[2]]

    def wait_until_stopped(self, goal, check=None):
        """Confirm fresh odometry hold after Nav2 arrival without map-pose correction."""
        tf_age_s, scan_age_s, wait_stop_s = self._limits()
        wall_age_s = self._wall_limit()
        max_age_ns = int(tf_age_s * 1e9)
        deadline = time.monotonic() + wait_stop_s
        first = last_stamp = None
        while rclpy.ok() and time.monotonic() < deadline:
            if check is not None:
                check()
            if goal.is_cancel_requested:
                raise RuntimeError("MoveTo canceled while verifying stop")
            self.stop()
            measurement = self.odom
            clock = self.node.get_clock().now().nanoseconds
            if measurement is not None:
                received, stamp, motion, pose = measurement
                speed = math.hypot(motion.linear.x, motion.linear.y)
                turn_rate = abs(motion.angular.z)
                if (time.monotonic()-received <= wall_age_s and abs(clock-stamp) <= max_age_ns
                        and all(map(math.isfinite, (*pose, speed, turn_rate)))
                        and speed <= STOP_SPEED_LIMIT_MPS and turn_rate <= STOP_TURN_LIMIT_RADPS):
                    if (first is None or not 0 <= stamp-last_stamp <= max_age_ns
                            or math.dist(pose[:2], first[1][:2]) > STOP_DRIFT_M
                            or abs(math.remainder(pose[2]-first[1][2], math.tau)) > STOP_DRIFT_RAD):
                        first = max(clock, stamp), pose
                    last_stamp = stamp
                    if min(clock, stamp)-first[0] >= STOP_HOLD_NS:
                        return
                else:
                    first = last_stamp = None
            else:
                first = last_stamp = None
            time.sleep(.05)
        raise RuntimeError("MoveTo WAIT could not verify a continuous odometry stop")

    def settle(self, goal, target, check=None):
        tf_age_s, scan_age_s, wait_stop_s = self._limits()
        wall_age_s = self._wall_limit()
        max_age_ns = int(tf_age_s * 1e9)
        deadline = time.monotonic() + (45.0 if self.terminal_timeout_sim else wait_stop_s)
        sim_started = self.node.get_clock().now().nanoseconds
        stable_since = None
        previous_stable_stamp = None
        stable_poses = []
        invalid_since = None
        last_clock = self.node.get_clock().now().nanoseconds
        clock_seen = time.monotonic()
        last_sample = "no valid pose"
        while rclpy.ok() and time.monotonic() < deadline:
            if check is not None:
                check()
            if goal.is_cancel_requested:
                raise RuntimeError("Terminal correction canceled")
            clock = self.node.get_clock().now().nanoseconds
            if self.terminal_timeout_sim and clock - sim_started > self.terminal_timeout_sim * 1e9:
                raise RuntimeError("Terminal pose failed to stabilize before the simulation timeout")
            if clock < last_clock:
                raise RuntimeError("Simulation clock reset during terminal correction")
            if clock != last_clock:
                last_clock, clock_seen = clock, time.monotonic()
            measurement = self.odom
            if (time.monotonic()-clock_seen > wall_age_s or measurement is None
                    or time.monotonic()-measurement[0] > wall_age_s):
                raise RuntimeError("Terminal correction lost the clock or filtered odometry")
            stamp, motion, odom_pose = measurement[1:]
            if abs(clock - stamp) > max_age_ns:
                raise RuntimeError("Filtered odometry stamp is stale")
            speed = math.hypot(motion.linear.x, motion.linear.y)
            turn_rate = abs(motion.angular.z)
            stopped = speed <= STOP_SPEED_LIMIT_MPS and turn_rate <= STOP_TURN_LIMIT_RADPS
            try:
                px, py, angle = self.estimated_pose()
            except (RuntimeError, TransformException) as error:
                self.publisher.publish(Twist())
                stable_since = previous_stable_stamp = None
                stable_poses.clear()
                invalid_since = time.monotonic() if invalid_since is None else invalid_since
                if time.monotonic()-invalid_since > wall_age_s:
                    raise RuntimeError(f"Terminal pose unavailable for {wall_age_s:g} seconds: {error}") from error
                time.sleep(.05)
                continue
            invalid_since = None
            x, y = target.position.x-px, target.position.y-py
            heading = yaw(target.orientation)-angle
            if not all(map(math.isfinite, (x, y, heading, speed, turn_rate, *odom_pose))):
                raise RuntimeError("Terminal pose or velocity is not finite")
            heading = math.atan2(math.sin(heading), math.cos(heading))
            distance = math.hypot(x, y)
            last_sample = (f"position error={distance:.3f} m, yaw error={heading:.3f} rad, "
                           f"speed={speed:.3f} m/s, yaw speed={turn_rate:.3f} rad/s")
            if distance > .18 or abs(heading) > .35:
                raise RuntimeError("Pose is outside the terminal correction envelope")
            command = Twist()
            if distance > POSITION_TOLERANCE_M:
                gain = min(.075, max(.035, .9*distance))/distance
                c, s = math.cos(angle), math.sin(angle)
                command.linear.x, command.linear.y = gain*(c*x+s*y), gain*(-s*x+c*y)
            if abs(heading) > HEADING_TOLERANCE_RAD:
                command.angular.z = math.copysign(min(.14, max(.05, 1.1*abs(heading))), heading)
            in_tolerance = distance <= POSITION_TOLERANCE_M and abs(heading) <= HEADING_TOLERANCE_RAD
            if in_tolerance and stopped:
                map_pose = (px, py, angle)
                drifted = any(
                    math.dist(current[:2], previous[:2]) > STOP_DRIFT_M
                    or abs(math.remainder(current[2] - previous[2], 2. * math.pi)) > STOP_DRIFT_RAD
                    for old_map, old_odom in stable_poses
                    for current, previous in ((map_pose, old_map), (odom_pose, old_odom))
                )
                # A fresh speed sample alone cannot establish a stop. Track
                # displacement from the first stationary sample as well.
                if (stable_since is None or previous_stable_stamp is None
                        or not 0 <= stamp - previous_stable_stamp <= max_age_ns or drifted):
                    stable_since = clock
                    stable_poses.clear()
                if not stable_poses or stamp != previous_stable_stamp:
                    stable_poses.append((map_pose, odom_pose))
                previous_stable_stamp = stamp
                if min(clock, stamp) - stable_since >= STOP_HOLD_NS:
                    self.node.get_logger().info(f"Terminal pose held for at least 1.0 s: {last_sample}")
                    return
            else:
                stable_since = previous_stable_stamp = None
                stable_poses.clear()
            self.publisher.publish(command)
            time.sleep(.05)
        raise RuntimeError(f"Terminal pose timed out: {last_sample}")
