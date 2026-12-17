"""Run a bounded ROS Jazzy synthetic wheel/IMU/EKF check in domain 157."""
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tempfile

import yaml

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Empty


def main():
    if (os.environ.get("ROS_DOMAIN_ID") != "157"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        raise RuntimeError("requires ROS_DOMAIN_ID=157 and LOCALHOST discovery")
    namespace = f"/sensor_input_check_{os.getpid()}"
    common = ["--ros-args", "-r", f"__ns:={namespace}", "-r", "/clock:=clock"]
    names = ["fl", "fr", "rl", "rr"]
    matrix = [10., -10., -5., 10., 10., 5., 10., 10., -5., 10., -10., 5.]
    ekf_command = [
        "/opt/ros/jazzy/lib/robot_localization/ekf_node", *common,
        "--params-file", "robotics/repair_navigation/params/ekf_sensor.yaml", "-r", "/tf:=tf",
    ]
    rclpy.init()
    node = rclpy.create_node("synthetic_input", namespace=namespace)
    processes = []
    config = tempfile.TemporaryDirectory(prefix="sensor-ekf-")
    try:
        wheels = node.create_publisher(JointState, "wheel_states", 20)
        imu = node.create_publisher(Imu, "imu", 20)
        clock = node.create_publisher(Clock, "clock", 10)
        samples, transforms, wheel_samples = [], [], []
        node.create_subscription(Odometry, "odometry/filtered", samples.append, 20)
        node.create_subscription(Odometry, "wheel/odom", wheel_samples.append, 20)
        node.create_subscription(TFMessage, "tf", transforms.append, 20)
        wheel_yaml = Path(config.name) / "wheel.yaml"
        wheel_yaml.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
            "wheel_names": names, "wheel_rate_matrix": matrix,
        }}}))
        wheel_launch = [sys.executable, __file__, "--wheel-launch", str(wheel_yaml), namespace]
        processes.append(subprocess.Popen(wheel_launch))

        parameters = node.create_client(GetParameters, "wheel_odometry/get_parameters")
        assert parameters.wait_for_service(timeout_sec=8.0), "wheel node failed to initialize"
        request = GetParameters.Request(names=["wheel_names", "wheel_rate_matrix", "use_sim_time"])
        response = parameters.call_async(request)
        rclpy.spin_until_future_complete(node, response, timeout_sec=3.0)
        assert response.done()
        wheel_names, wheel_matrix, sim_time = response.result().values
        assert wheel_names.type == ParameterType.PARAMETER_STRING_ARRAY
        assert wheel_names.string_array_value == names
        assert wheel_matrix.type == ParameterType.PARAMETER_DOUBLE_ARRAY
        assert list(wheel_matrix.double_array_value) == matrix
        assert sim_time.bool_value
        assert node.count_publishers(f"{namespace}/wheel/odom") == 1
        print("ROS launch delivered STRING_ARRAY, DOUBLE_ARRAY and use_sim_time", flush=True)
        processes.append(subprocess.Popen(ekf_command))

        def wait_for_ekf(epoch):
            deadline = time.monotonic() + 10.0
            while imu.get_subscription_count() == 0:
                clock.publish(Clock(clock=Time(sec=epoch)))
                if time.monotonic() >= deadline or processes[1].poll() is not None:
                    raise RuntimeError("EKF IMU subscription did not become ready")
                rclpy.spin_once(node, timeout_sec=0.05)

        wait_for_ekf(10)

        def feed(epoch, rates=(1., 3., 1., 3.), count=80):
            for step in range(1, count + 1):
                stamp = Time(sec=epoch + step // 30, nanosec=(step % 30) * 1_000_000_000 // 30)
                clock.publish(Clock(clock=stamp))
                joint = JointState(name=names, velocity=rates)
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
        if "--reset-service" in sys.argv:
            feed(1, count=40)
            assert wheel_samples[-1].header.stamp.sec < 4
            print(f"automatic rewind EKF stamp={samples[-1].header.stamp.sec}", flush=True)
            reset_services = [name for name, types in node.get_service_names_and_types()
                              if name.startswith(namespace + "/") and name.endswith("/reset")
                              and "std_srvs/srv/Empty" in types]
            assert len(reset_services) == 1, node.get_service_names_and_types()
            reset = node.create_client(Empty, reset_services[0])
            assert reset.wait_for_service(timeout_sec=3.)
            response = reset.call_async(Empty.Request())
            rclpy.spin_until_future_complete(node, response, timeout_sec=3.)
            assert response.done() and response.result() is not None
            print(f"called {reset_services[0]}", flush=True)
        else:
            processes[1].terminate()
            processes[1].wait(timeout=5)
            feed(1)
            assert wheel_samples[-1].header.stamp.sec < 4
            processes[1] = subprocess.Popen(ekf_command)
            wait_for_ekf(4)
        feed(4)
        assert 4 <= samples[-1].header.stamp.sec < 7
        assert abs(samples[-1].twist.twist.linear.x - 0.2) < 0.03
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
                        epoch = "initial" if stamp.sec >= 10 else "rewind" if stamp.sec < 4 else "restart"
                        series = f"{label}_{epoch}"
                        writer.writerow([series, stamp.sec + stamp.nanosec / 1e9,
                                         twist.linear.x, twist.angular.z])
    finally:
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        config.cleanup()
        node.destroy_node()
        rclpy.shutdown()


def launch_wheel(params_file, namespace):
    from launch import LaunchDescription, LaunchService
    from launch_ros.actions import Node

    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription([Node(
        executable=sys.executable,
        arguments=["-m", "repair_navigation.wheel_odometry"],
        namespace=namespace,
        parameters=[params_file, {"use_sim_time": True}],
        remappings=[("/clock", "clock")],
        output="screen",
    )]))
    return service.run()


if __name__ == "__main__":
    if sys.argv[1:2] == ["--wheel-launch"]:
        sys.exit(launch_wheel(*sys.argv[2:]))
    main()
