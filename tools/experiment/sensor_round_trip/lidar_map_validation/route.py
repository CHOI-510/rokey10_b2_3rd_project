"""Evaluate a route through the existing MoveTo action."""
import argparse
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Log
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from repair_common.config_loader import load_locations, location_xyyaw
from repair_interfaces.action import MoveTo
from rosgraph_msgs.msg import Clock


def wait(node, ready, seconds):
    deadline = time.monotonic() + seconds
    while rclpy.ok() and not ready():
        if time.monotonic() >= deadline:
            raise TimeoutError("Route test wait expired")
        rclpy.spin_once(node, timeout_sec=0.1)


def stationary_window(samples, x, y, yaw):
    best, current = [], []
    for stamp, px, py, angle in samples:
        distance = math.hypot(px - x, py - y)
        heading = abs(math.degrees(math.remainder(angle - yaw, math.tau)))
        if current and (stamp <= current[-1][0] or stamp - current[-1][0] > .35):
            current = []
        if distance > .10 or heading > 3.0:
            current = []
            continue
        current.append((stamp, distance, heading))
        if not best or stamp - current[0][0] > best[-1][0] - best[0][0]:
            best = current.copy()
    if not best:
        return {"hold_sim_s": 0.0, "passed": False}
    hold = best[-1][0] - best[0][0]
    return {"hold_sim_s": hold, "passed": hold >= 1.0,
            "max_position_error_m": max(sample[1] for sample in best),
            "max_yaw_error_deg": max(sample[2] for sample in best)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--return-only", action="store_true")
    args = parser.parse_args()
    output = args.output
    goals = ("charge_A",) if args.return_only else ("charge_A", "tool_rack", "lift_1_wait", "charge_A")
    rclpy.init()
    node = Node("unified_route_test", namespace="robot1")
    samples, results = [], []
    sim_time = 0
    clock_ticks = 0
    observed = {}
    recoveries = []
    reapproaches = []
    preflight = []
    gate = node.create_client(Trigger, "move_to_server/drive_ready")
    locs = load_locations()

    def track(message):
        p, q = message.pose.position, message.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        stamp = message.header.stamp
        samples.append((stamp.sec + stamp.nanosec / 1e9, p.x, p.y, yaw))

    def clock(message):
        nonlocal sim_time, clock_ticks
        new_time = message.clock.sec + message.clock.nanosec / 1e9
        if new_time > sim_time:
            clock_ticks += 1
            observed["clock"] = time.monotonic()
        sim_time = new_time

    def rosout(message):
        if message.name != "robot1.move_to_server":
            return
        if message.msg.startswith("Automatic recovery:"):
            recoveries.append(message.msg)
        if message.msg == "Automatic reapproach accepted":
            reapproaches.append(message.msg)

    def ready():
        stable_from = None
        last_reason = None
        deadline = time.monotonic() + 45
        initial_ticks = clock_ticks
        while time.monotonic() < deadline:
            request = gate.call_async(Trigger.Request())
            wait(node, request.done, 3)
            reply = request.result()
            now = time.monotonic()
            live = all(now - observed.get(topic, 0) <= .35 for topic in ("clock", "scan", "icp"))
            reason = reply.message if reply and not reply.success else (
                "waiting for fresh advancing clock, scan and ICP" if not live else None
            )
            if not reply:
                reason = "Drive Gate service unavailable"
            if reason != last_reason:
                preflight.append({"sim_s": sim_time, "state": reason or "Drive Gate ready"})
                last_reason = reason
            if reason is None:
                stable_from = stable_from or now
                if now - stable_from >= 1.0 and clock_ticks - initial_ticks >= 5:
                    preflight.append({"sim_s": sim_time, "state": "Drive Gate ready continuously for 1 wall s"})
                    return
            else:
                stable_from = None
            pause_until = time.monotonic() + .12
            wait(node, lambda: time.monotonic() >= pause_until, .5)
        raise TimeoutError(f"Drive preflight failed: {last_reason}")

    node.create_subscription(PoseStamped, "sim_gt_pose", track, 10)
    node.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)
    node.create_subscription(Log, "/rosout", rosout, 20)
    node.create_subscription(LaserScan, "scan",
                             lambda _: observed.update(scan=time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(Odometry, "lidar/odom",
                             lambda _: observed.update(icp=time.monotonic()), qos_profile_sensor_data)
    client = ActionClient(node, MoveTo, "move_to")
    if not client.wait_for_server(timeout_sec=20):
        raise RuntimeError("MoveTo server is unavailable")
    legs = []
    try:
        if not gate.wait_for_service(timeout_sec=20):
            raise RuntimeError("Drive Gate readiness service unavailable")
        wait(node, lambda: sim_time >= 25.0, 65)
        for name in goals:
            ready()
            x, y, yaw = location_xyyaw(locs, name)
            event = {"goal": name, "target": [x, y, yaw]}
            results.append(event)
            legs.append((len(samples), len(recoveries), len(reapproaches), event))
            started_wall = time.monotonic()
            started_sim = sim_time
            sent = client.send_goal_async(MoveTo.Goal(x=x, y=y, yaw=yaw, mode="FINAL"))
            wait(node, sent.done, 10)
            goal = sent.result()
            if goal is None or not goal.accepted:
                raise RuntimeError(f"{name}: MoveTo rejected")
            pending = goal.get_result_async()
            try:
                while rclpy.ok() and not pending.done():
                    if not client.server_is_ready():
                        raise RuntimeError("MoveTo action server disconnected")
                    rclpy.spin_once(node, timeout_sec=.1)
                if not pending.done():
                    raise RuntimeError("ROS shut down before MoveTo returned")
            except KeyboardInterrupt:
                cancel = goal.cancel_goal_async()
                wait(node, cancel.done, 10)
                raise
            result = pending.result()
            event["status"] = result.status
            event["elapsed_wall_s"] = time.monotonic() - started_wall
            event["elapsed_sim_s"] = sim_time - started_sim
            event["action_end_sample"] = len(samples)
            if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.success:
                raise RuntimeError(f"{name}: MoveTo failed with status {result.status}")
            start = len(samples)
            # Give the ROS graph time to deliver a complete post-result window.
            end = time.monotonic() + 4
            wait(node, lambda: time.monotonic() >= end, 5)
            window = samples[start:]
            event["hold_end_sample"] = len(samples)
            event.update(stationary_window(window, x, y, yaw))
    finally:
        for index, (start, first_recovery, first_retry, event) in enumerate(legs):
            next_start, next_recovery, next_retry, _ = legs[index + 1] if index + 1 < len(legs) else (
                len(samples), len(recoveries), len(reapproaches), None)
            traveled = samples[max(0, start - 1):event.get("action_end_sample", next_start)]
            event["distance_m"] = sum(math.hypot(b[1] - a[1], b[2] - a[2])
                                      for a, b in zip(traveled, traveled[1:])) if traveled else None
            event["recovery_attempts"] = next_recovery - first_recovery
            event["automatic_reapproaches"] = next_retry - first_retry
            if traveled:
                _, px, py, actual_yaw = traveled[-1]
                tx, ty, tyaw = event["target"]
                event["result_position_error_m"] = math.hypot(px - tx, py - ty)
                event["result_yaw_error_deg"] = abs(math.degrees(math.remainder(actual_yaw - tyaw, math.tau)))
        output.write_text(json.dumps(results, indent=2) + "\n")
        output.with_name("preflight.json").write_text(json.dumps(preflight, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    return 0 if all(event.get("passed") for event in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
