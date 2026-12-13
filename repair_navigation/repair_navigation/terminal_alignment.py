"""Ridgeback terminal pose correction after successful Nav2 navigation."""

import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TerminalAlignment:
    def __init__(self, node):
        self.node = node
        self.odom = None
        self.refine = node.declare_parameter("scan_refine", False).value
        self.terminal_timeout_sim = node.declare_parameter("terminal_timeout_sim_sec", 0.0).value
        self.scans = deque(maxlen=6)
        self.refiner = None
        self.scan_solution = None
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
        self.odom = (time.monotonic(), Time.from_msg(msg.header.stamp).nanoseconds,
                     msg.twist.twist)

    def receive_scan(self, msg):
        self.scans.append((time.monotonic(), msg))

    def receive_map(self, msg):
        from .scan_refinement import ScanRefinement

        try:
            self.refiner = ScanRefinement(msg)
        except ValueError as error:
            self.refiner = None
            self.node.get_logger().warning(str(error))
        self.scan_solution = None

    def estimated_pose(self):
        def vector(transform):
            return np.array((transform.translation.x, transform.translation.y, yaw(transform.rotation)))

        latest_tf = self.buffer.lookup_transform("map", "base_link", Time())
        stamp = Time.from_msg(latest_tf.header.stamp).nanoseconds
        if abs(self.node.get_clock().now().nanoseconds - stamp) > 350_000_000:
            raise RuntimeError("Terminal pose TF is stale")
        latest = vector(latest_tf.transform)
        if not self.refine:
            return latest, stamp
        from .scan_refinement import rotation

        tf_time = Time.from_msg(latest_tf.header.stamp).nanoseconds
        scan = next((sample for sample in reversed(tuple(self.scans))
                     if Time.from_msg(sample[1].header.stamp).nanoseconds <= tf_time), None)
        refiner = self.refiner
        if scan is None or refiner is None or time.monotonic()-scan[0] > .35:
            raise RuntimeError("No fresh scan or static map for terminal registration")
        if self.scan_solution is None or self.scan_solution[0] != scan[0]:
            when = Time.from_msg(scan[1].header.stamp)
            seed = vector(self.buffer.lookup_transform("map", "base_link", when).transform)
            mount = vector(self.buffer.lookup_transform(
                "base_link", scan[1].header.frame_id, Time()).transform)
            fit = refiner.fit(scan[1], seed, mount)
            self.scan_solution = scan[0], seed, fit
        _, seed, fit = self.scan_solution
        refined = np.r_[fit[:2] + rotation(fit[2]-seed[2]) @ (latest[:2]-seed[:2]),
                        fit[2]+latest[2]-seed[2]]
        return refined, stamp

    def settle(self, goal, target):
        deadline = time.monotonic() + (45.0 if self.terminal_timeout_sim else 16.0)
        sim_started = self.node.get_clock().now().nanoseconds
        stable_since = None
        holding = False
        departed_since = None
        reentries = 0
        invalid_since = None
        last_clock = self.node.get_clock().now().nanoseconds
        clock_seen = time.monotonic()
        last_sample = "no valid pose"
        best_hold_ns = 0
        missing_pose = outside_hold = linear_blocks = angular_blocks = 0
        while rclpy.ok() and time.monotonic() < deadline:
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
            if (time.monotonic()-clock_seen > .35 or measurement is None
                    or time.monotonic()-measurement[0] > .35):
                raise RuntimeError("Terminal correction lost the clock or filtered odometry")
            stamp, motion = measurement[1:]
            if abs(clock - stamp) > 350_000_000:
                raise RuntimeError("Filtered odometry stamp is stale")
            speed = math.hypot(motion.linear.x, motion.linear.y)
            turn_rate = abs(motion.angular.z)
            stopped = speed <= .005 and turn_rate <= .01
            try:
                (px, py, angle), tf_stamp = self.estimated_pose()
            except (RuntimeError, TransformException) as error:
                self.publisher.publish(Twist())
                # A missing pose breaks continuous verification even if odom reports zero.
                stable_since = None
                missing_pose += 1
                invalid_since = time.monotonic() if invalid_since is None else invalid_since
                if time.monotonic()-invalid_since > .35:
                    raise RuntimeError(f"Terminal pose unavailable for 0.35 seconds: {error}") from error
                time.sleep(.05)
                continue
            invalid_since = None
            x, y = target.position.x-px, target.position.y-py
            heading = yaw(target.orientation)-angle
            heading = math.atan2(math.sin(heading), math.cos(heading))
            distance = math.hypot(x, y)
            last_sample = (f"position error={distance:.3f} m, yaw error={heading:.3f} rad, "
                           f"speed={speed:.4f} m/s, yaw speed={turn_rate:.4f} rad/s, "
                           f"TF age={(clock - tf_stamp) / 1e6:.1f} ms, "
                           f"odom stamp age={(clock - stamp) / 1e6:.1f} ms")
            if distance > .18 or abs(heading) > .35:
                raise RuntimeError("Pose is outside the terminal correction envelope")
            command = Twist()
            if not holding and distance <= .012 and abs(heading) <= .017:
                holding = True
            if holding and (distance > .018 or abs(heading) > .027):
                departed_since = clock if departed_since is None else departed_since
                if clock-departed_since >= 200_000_000:
                    if reentries:
                        raise RuntimeError("Terminal pose did not remain in its hold envelope")
                    holding = False
                    reentries += 1
                    stable_since = None
            else:
                departed_since = None
            if not holding and distance > .012:
                gain = min(.075, max(.035, .9*distance))/distance
                c, s = math.cos(angle), math.sin(angle)
                command.linear.x, command.linear.y = gain*(c*x+s*y), gain*(-s*x+c*y)
            if not holding and abs(heading) > .017:
                command.angular.z = math.copysign(min(.14, max(.05, 1.1*abs(heading))), heading)
            if not holding or departed_since is not None:
                outside_hold += 1
                stable_since = None
            elif not stopped:
                linear_blocks += speed > .005
                angular_blocks += turn_rate > .01
                stable_since = None
            else:
                stable_since = clock if stable_since is None else stable_since
                best_hold_ns = max(best_hold_ns, clock - stable_since)
                if clock - stable_since >= 1_000_000_000:
                    return
            self.publisher.publish(command)
            time.sleep(.05)
        raise RuntimeError(
            f"Terminal pose timed out: {last_sample}; best continuous hold={best_hold_ns / 1e9:.3f} sim s, "
            f"outside hold={outside_hold}, missing pose={missing_pose}, "
            f"linear stop blocks={linear_blocks}, angular stop blocks={angular_blocks}"
        )
