"""Verify four real, namespaced Jazzy wheel nodes with synthetic motion and faults."""

import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from builtin_interfaces.msg import Time


def stamp_message(seconds):
    sec, nanosec = divmod(round(seconds * 1_000_000_000), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


NAMES = ["fl", "fr", "rl", "rr"]
MATRIX = np.array([[10., -10., -5.], [10., 10., 5.],
                   [10., 10., -5.], [10., -10., 5.]])
MOTIONS = [(0., 0., 0.), (0.3, 0., 0.), (-0.3, 0., 0.),
           (0., 0.2, 0.), (0., -0.2, 0.), (0., 0., 0.4),
           (0., 0., -0.4), (0.2, -0.1, 0.3)]


def main():
    if (os.environ.get("ROS_DOMAIN_ID"), os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")) != (
            "157", "LOCALHOST"):
        raise RuntimeError("requires domain 157 LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("wheel_recovery_check")
    outcomes = []
    processes = []

    def spin(seconds=0.08):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0., end - time.monotonic()))

    try:
        with tempfile.TemporaryDirectory(prefix="wheel-recovery-") as directory:
            config = Path(directory) / "wheel.yaml"
            config.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
                "wheel_names": NAMES, "wheel_rate_matrix": MATRIX.ravel().tolist(), "max_dt": 0.35}}}))
            robots = {}
            for index in range(1, 5):
                namespace = f"/wheel_recovery_{os.getpid()}/robot{index}"
                command = [sys.executable, str(Path(__file__).with_name("check_sensor_ekf.py")),
                           "--wheel-launch", str(config), namespace]
                processes.append(subprocess.Popen(command))
                samples = []
                robots[index] = (
                    node.create_publisher(Clock, namespace + "/clock", 10),
                    node.create_publisher(JointState, namespace + "/wheel_states", 20),
                    samples,
                )
                node.create_subscription(Odometry, namespace + "/wheel/odom", samples.append, 20)

            deadline = time.monotonic() + 10
            while not all(p.get_subscription_count() for _, p, _ in robots.values()):
                assert time.monotonic() < deadline
                spin()

            def send(robot, now, stamp, rates, names=NAMES, position=()):
                clock, publisher, _ = robots[robot]
                clock.publish(Clock(clock=stamp_message(now)))
                spin(0.04)
                if rates is not None:
                    msg = JointState(name=names, velocity=list(rates), position=list(position))
                    msg.header.stamp = stamp_message(stamp)
                    publisher.publish(msg)
                spin()

            for step, _ in enumerate(MOTIONS):
                for index, (_, _, samples) in robots.items():
                    twist = MOTIONS[(step + index - 1) % len(MOTIONS)]
                    before = [len(entry[2]) for entry in robots.values()]
                    now = 10.0 + step * 0.1
                    send(index, now, now, MATRIX @ twist)
                    assert [len(entry[2]) - count for entry, count in zip(robots.values(), before)] == [
                        int(i == index) for i in robots]
                    observed = samples[-1].twist.twist
                    actual = (observed.linear.x, observed.linear.y, observed.angular.z)
                    assert np.allclose(twist, actual, atol=1e-9)
                    outcomes.append((index, now, *twist, *actual))

            samples = robots[1][2]
            rates = MATRIX @ (0.3, 0., 0.)
            before = len(samples)
            for now, stamp, values, names, position in (
                (10.8, 10.7, rates, NAMES, ()),                  # duplicate
                (10.9, 10.65, rates, NAMES, ()),                 # reordered
                (11., 10.5, rates, NAMES, ()),                   # delayed
                (11.1, 11.1, rates[:3], NAMES[:3], ()),          # missing
                (11.2, 11.2, rates, ["fl", "fl", "rl", "rr"], ()),
                (11.3, 11.3, rates, ["fl", "bad", "rl", "rr"], ()),
                (11.4, 11.4, [float("nan"), *rates[1:]], NAMES, ()),
                (11.5, 11.5, rates, NAMES, [0., 0., 0., float("inf")]),
            ):
                send(1, now, stamp, values, names, position)
                assert len(samples) == before
            send(1, 11.6, 11.6, rates)
            assert samples[-1].pose.pose.position == samples[-2].pose.pose.position

            pose = samples[-1].pose.pose.position
            send(1, 12.3, 12.3, None)
            assert len(samples) == before + 1
            send(1, 12.4, 12.4, rates)
            assert samples[-1].pose.pose.position == pose
            send(1, 12.5, 12.5, rates)
            assert not np.isclose(samples[-1].pose.pose.position.x, pose.x)
            pose = samples[-1].pose.pose.position
            send(1, 12.6, 12.6, [float("inf"), *rates[1:]])
            send(1, 12.7, 12.7, rates)
            assert samples[-1].pose.pose.position == pose
            send(1, 1.0, 1.0, rates)
            assert samples[-1].header.stamp.sec == 1
            assert samples[-1].pose.pose.position.x == 0.
            assert [len(robots[i][2]) for i in (2, 3, 4)] == [8, 8, 8]

            print("32 twist comparisons, 9 rejected samples, 4 independent namespaces; "
                  "invalid data, silence and clock rewind recovery passed")
            if "EXPERIMENT_RUN_DIR" in os.environ:
                with (Path(os.environ["EXPERIMENT_RUN_DIR"]) / "measurements.csv").open("w") as file:
                    writer = csv.writer(file)
                    writer.writerow(["series", "sim_s", "expected_vx_m_s", "expected_vy_m_s",
                                     "expected_wz_rad_s", "vx_m_s", "vy_m_s", "wz_rad_s"])
                    writer.writerows(outcomes)
    finally:
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
