"""Exercise the real wheel odometry node with synthetic ROS JointState messages."""

import argparse
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from repair_navigation.wheel_odometry import WheelOdometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--clock-reset', action='store_true')
    args = parser.parse_args()
    # Matches the synthetic matrix in test_wheel_kinematics.py.
    names = ['synthetic_fl', 'synthetic_fr', 'synthetic_rl', 'synthetic_rr']
    matrix = [10.0, -10.0, -5.0, 10.0, 10.0, 5.0,
              10.0, 10.0, -5.0, 10.0, -10.0, 5.0]
    rclpy.init(args=['--ros-args', '-r', '__ns:=/wheel_validation',
                     '-p', 'use_sim_time:=true', '-p', f'wheel_names:={names}', '-p', f'wheel_rate_matrix:={matrix}'])
    wheel = WheelOdometry()
    probe = rclpy.create_node('wheel_probe')
    publisher = probe.create_publisher(JointState, 'wheel_states', 20)
    clock_publisher = probe.create_publisher(Clock, '/clock', 10)
    received = []
    probe.create_subscription(Odometry, 'wheel/odom', received.append, 10)

    def spin_until(predicate):
        deadline = time.monotonic() + 3
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(wheel, timeout_sec=0.01)
            rclpy.spin_once(probe, timeout_sec=0.01)
        return predicate()

    def set_clock(seconds, nanoseconds=0):
        message = Clock()
        message.clock.sec = seconds
        message.clock.nanosec = nanoseconds
        clock_publisher.publish(message)
        assert spin_until(
            lambda: wheel.get_clock().now().nanoseconds == seconds * 10**9 + nanoseconds)

    def send(seconds, nanoseconds, expect=True, twist=(1.0, 0.0, 0.0), bad_joint=False):
        message = JointState()
        message.header.stamp.sec = seconds
        message.header.stamp.nanosec = nanoseconds
        message.name = names[::-1]
        message.velocity = [
            sum(value * axis for value, axis in zip(matrix[i:i + 3], twist))
            for i in (9, 6, 3, 0)
        ]
        if bad_joint:
            message.name[0] = 'unexpected_joint'
        initial_count = len(received)
        # WheelOdometry rejects samples far from /clock; advance sim time with the data
        # (never backward: stale-stamp cases keep the later clock).
        if seconds * 10**9 + nanoseconds > wheel.get_clock().now().nanoseconds:
            set_clock(seconds, nanoseconds)
        publisher.publish(message)
        observed = spin_until(lambda: len(received) > initial_count)
        assert observed == expect, f'wheel/odom at {seconds}.{nanoseconds:09d}: {observed}'

    try:
        assert spin_until(lambda: publisher.get_subscription_count() == 1
                          and probe.count_publishers('wheel/odom') == 1)
        assert spin_until(lambda: clock_publisher.get_subscription_count() >= 1)
        set_clock(100)
        send(100, 0)
        send(100, 100_000_000)
        output = received[-1]
        assert math.isclose(output.twist.twist.linear.x, 1.0, abs_tol=1e-9)
        assert math.isclose(output.pose.pose.position.x, 0.1, abs_tol=1e-9)
        assert (output.header.frame_id, output.child_frame_id) == ('odom', 'base_link')
        print('Synthetic: 2 samples; 1 m/s; 0.1 m in 0.1 s message time', flush=True)
        if args.clock_reset:
            set_clock(1)
            send(1, 100_000_000)
            assert received[-1].header.stamp.sec == 1
        else:
            send(102, 0)   # gap sample: velocity published, pose not integrated across the gap
            assert math.isclose(received[-1].pose.pose.position.x, 0.1, abs_tol=1e-9)
            send(102, 100_000_000)
            assert math.isclose(received[-1].pose.pose.position.x, 0.2, abs_tol=1e-9)
            print('Synthetic: gap skipped and sampling recovered without integrating the gap')
            motions = [(-1.0, 0.0, 0.0), (0.0, 0.4, 0.0), (0.0, -0.4, 0.0),
                       (0.0, 0.0, -0.5), (0.0, 0.0, 0.5), (0.3, -0.2, 0.4)]
            for index, expected in enumerate(motions, 2):
                send(102, index * 100_000_000, twist=expected)
                actual = received[-1].twist.twist
                assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(
                    (actual.linear.x, actual.linear.y, actual.angular.z), expected))
            send(102, 800_000_000, expect=False, bad_joint=True)
            send(101, 100_000_000, expect=False)
            send(102, 900_000_000)
            print('Synthetic: six directional/mixed twists, bad joint and stale stamp verified')
    finally:
        probe.destroy_node()
        wheel.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
