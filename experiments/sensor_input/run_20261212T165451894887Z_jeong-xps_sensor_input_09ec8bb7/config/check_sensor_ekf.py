"""Run a bounded ROS Jazzy synthetic wheel/IMU/EKF check in domain 157."""
import csv
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage


def main():
    if (os.environ.get("ROS_DOMAIN_ID") != "157"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        raise RuntimeError("requires ROS_DOMAIN_ID=157 and LOCALHOST discovery")
    namespace = "/sensor_input_check"
    common = ["--ros-args", "-r", f"__ns:={namespace}"]
    names = ["fl", "fr", "rl", "rr"]
    wheel_command = [
        sys.executable, "-m", "repair_navigation.wheel_odometry", *common,
        "-p", "use_sim_time:=true", "-p", f"wheel_names:={names}",
        "-p", "wheel_rate_matrix:=[10.,-10.,-5.,10.,10.,5.,10.,10.,-5.,10.,-10.,5.]",
    ]
    ekf_command = [
        "/opt/ros/jazzy/lib/robot_localization/ekf_node", *common,
        "--params-file", "repair_navigation/params/ekf_sensor.yaml", "-r", "/tf:=tf",
    ]
    rclpy.init()
    node = rclpy.create_node("synthetic_input", namespace=namespace)
    processes = []
    try:
        wheels = node.create_publisher(JointState, "wheel_states", 20)
        imu = node.create_publisher(Imu, "imu", 20)
        clock = node.create_publisher(Clock, "/clock", 10)
        samples, transforms, wheel_samples = [], [], []
        node.create_subscription(Odometry, "odometry/filtered", samples.append, 20)
        node.create_subscription(Odometry, "wheel/odom", wheel_samples.append, 20)
        node.create_subscription(TFMessage, "tf", transforms.append, 20)
        for command in (wheel_command, ekf_command):
            processes.append(subprocess.Popen(command))

        deadline = time.monotonic() + 5.0
        while min(wheels.get_subscription_count(), imu.get_subscription_count()) == 0:
            clock.publish(Clock(clock=Time(sec=10)))
            if time.monotonic() >= deadline or any(p.poll() is not None for p in processes):
                raise RuntimeError("wheel and IMU subscriptions did not become ready")
            rclpy.spin_once(node, timeout_sec=0.05)

        def feed(epoch):
            for step in range(1, 81):
                stamp = Time(sec=epoch + step // 30, nanosec=(step % 30) * 1_000_000_000 // 30)
                clock.publish(Clock(clock=stamp))
                joint = JointState(name=names, velocity=[1., 3., 1., 3.])
                joint.header.stamp = stamp
                wheels.publish(joint)
                gyro = Imu()
                gyro.header.stamp = stamp
                gyro.header.frame_id = "base_link"
                gyro.orientation_covariance[0] = -1.
                gyro.angular_velocity_covariance[8] = 0.01
                gyro.angular_velocity.z = 0.2
                imu.publish(gyro)
                until = time.monotonic() + 1.0 / 30.0
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=max(0., until - time.monotonic()))

        feed(10)
        assert samples and samples[-1].header.frame_id == "odom"
        assert samples[-1].child_frame_id == "base_link"
        print(f"first epoch wheel={len(wheel_samples)}, filtered={len(samples)}, "
              f"last vx={samples[-1].twist.twist.linear.x:.4f}", flush=True)
        assert abs(samples[-1].twist.twist.linear.x - 0.2) < 0.03
        assert abs(samples[-1].twist.twist.angular.z - 0.2) < 0.04
        assert any(t.header.frame_id == "odom" and t.child_frame_id == "base_link"
                   for message in transforms for t in message.transforms)
        feed(1)
        assert samples[-1].header.stamp.sec < 4
        assert wheel_samples[-1].header.stamp.sec < 4
        assert all(process.poll() is None for process in processes)
        print(f"filtered={len(samples)}, wheel={len(wheel_samples)}, tf={len(transforms)}")
        if "EXPERIMENT_RUN_DIR" in os.environ:
            with (Path(os.environ["EXPERIMENT_RUN_DIR"]) / "measurements.csv").open("w") as file:
                writer = csv.writer(file)
                writer.writerow(["series", "sim_s", "vx_m_s", "wz_rad_s"])
                for label, messages in (("wheel", wheel_samples), ("filtered", samples)):
                    for message in messages:
                        stamp = message.header.stamp
                        twist = message.twist.twist
                        series = f"{label}_{'reset' if stamp.sec < 4 else 'initial'}"
                        writer.writerow([series, stamp.sec + stamp.nanosec / 1e9,
                                         twist.linear.x, twist.angular.z])
    finally:
        for process in processes:
            if process.poll() is None:
                process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
