"""Drive the installed robot_localization EKF with synthetic wheel odom and IMU."""

import argparse
from contextlib import ExitStack
import math
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('params_file')
    parser.add_argument('--robots', type=int, choices=(1, 2, 4), default=1)
    parser.add_argument('--clock-reset', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('synthetic_ekf_probe')
    clock = node.create_publisher(Clock, '/clock', 10)
    outputs = {}
    edges = set()

    def save_output(robot, message):
        outputs[robot] = message

    def save_tf(robot, message):
        edges.update((robot, tf.header.frame_id, tf.child_frame_id) for tf in message.transforms)

    try:
        with ExitStack() as stack:
            inputs = []
            executable = get_package_prefix('robot_localization') + '/lib/robot_localization/ekf_node'
            for i in range(1, args.robots + 1):
                robot = f'/ekf_validation/robot{i}'
                process = subprocess.Popen([
                    executable, '--ros-args', '-r', f'__ns:={robot}', '-r', '/tf:=tf',
                    '-r', '__node:=ekf', '--params-file', args.params_file])
                stack.callback(stop, process)
                odom_pub = node.create_publisher(Odometry, robot + '/wheel/odom', 10)
                imu_pub = node.create_publisher(Imu, robot + '/imu', 10)
                inputs.append((robot, odom_pub, imu_pub, process))
                node.create_subscription(Odometry, robot + '/odometry/filtered',
                                         lambda msg, key=robot: save_output(key, msg), 10)
                node.create_subscription(TFMessage, robot + '/tf',
                                         lambda msg, key=robot: save_tf(key, msg), 10)
            deadline = time.monotonic() + 10
            while any(odom.get_subscription_count() != 1 or imu.get_subscription_count() != 1
                      for _, odom, imu, _ in inputs):
                assert time.monotonic() < deadline and all(p.poll() is None for _, _, _, p in inputs)
                startup_clock = Clock()
                startup_clock.clock.sec = 9
                clock.publish(startup_clock)
                rclpy.spin_once(node, timeout_sec=0.05)

            def feed(start_sec):
                for tick in range(100):
                    sample_clock = Clock()
                    sample_clock.clock.sec = start_sec + tick // 30
                    sample_clock.clock.nanosec = tick % 30 * 1_000_000_000 // 30
                    clock.publish(sample_clock)
                    for i, (_, odom_pub, imu_pub, _) in enumerate(inputs, start=1):
                        odom = Odometry()
                        odom.header.stamp = sample_clock.clock
                        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
                        odom.pose.pose.orientation.w = 1.0
                        odom.twist.twist.linear.x = i * 0.2
                        odom.twist.covariance = [0.01 if j % 7 == 0 else 0.0 for j in range(36)]
                        odom_pub.publish(odom)
                        imu = Imu()
                        imu.header.stamp = sample_clock.clock
                        imu.header.frame_id = 'base_link'
                        imu.orientation_covariance[0] = -1.0
                        imu.angular_velocity.z = i * 0.05
                        imu.angular_velocity_covariance[8] = 0.01
                        imu_pub.publish(imu)
                    deadline = time.monotonic() + 0.02
                    while time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=0.002)

            def verify(start_sec):
                for i, (robot, _, _, process) in enumerate(inputs, start=1):
                    assert process.poll() is None and robot in outputs, robot
                    assert (robot, 'odom', 'base_link') in edges, (robot, edges)
                    stamp = outputs[robot].header.stamp.sec
                    assert start_sec <= stamp < start_sec + 4, (robot, stamp)
                    twist = outputs[robot].twist.twist
                    assert math.isclose(twist.linear.x, i * 0.2, abs_tol=0.06), (robot, twist)
                    # Wheel reports zero yaw rate with the same variance as the IMU.
                    assert math.isclose(twist.angular.z, i * 0.025, abs_tol=0.012), (robot, twist)
                    print(f'{robot}: vx={twist.linear.x:.4f} m/s, wz={twist.angular.z:.4f} rad/s, TF observed, stamp={stamp} sim s')

            feed(10)
            verify(10)
            if args.clock_reset:
                outputs.clear()
                edges.clear()
                feed(1)
                verify(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
