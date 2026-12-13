"""Read-only L1 DDS, graph, action, and pose checks."""

import argparse
import os
import time
from collections import Counter

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_interfaces.action import MoveTo
from repair_interfaces.srv import Summon
from std_srvs.srv import SetBool


class Preflight:
    def __init__(self, node, robot, live, policy):
        self.node, self.robot, self.live = node, robot, live
        if (os.environ.get('ROS_DISTRO') != policy['adapter']['ros_distro']
                or os.environ.get('RMW_IMPLEMENTATION') != policy['rmw']
                or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != policy['dds_discovery']):
            raise RuntimeError('L1 DDS / ROS distro does not match Common policy')
        domain = int(os.environ.get('ROS_DOMAIN_ID', '-1'))
        if not 1 <= domain <= 232:
            raise RuntimeError('L1 requires a dedicated non-default ROS_DOMAIN_ID')
        self.move = ActionClient(node, MoveTo, f'/{robot}/move_to')
        self.summon = node.create_client(Summon, '/robot/summon')
        self.estop = node.create_client(SetBool, '/control/estop')
        self.active = False
        qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(GoalStatusArray, f'/{robot}/move_to/_action/status', self.on_action, qos)
        self.amcl = None
        self.tf = None
        if live:
            from repair_control.tf_pose import attach
            from nav2_msgs.action import NavigateToPose

            self.tf = attach(node, robot, require_odom=True)
            self.nav = ActionClient(node, NavigateToPose, f'/{robot}/navigate_to_pose')
        else:
            node.create_subscription(PoseWithCovarianceStamped, f'/{robot}/amcl_pose', self.on_pose, 10)

    def on_action(self, msg):
        self.active = any(goal.status in (1, 2, 3) for goal in msg.status_list)

    def request_stop(self):
        if self.counts()['control'] != 1 or not self.estop.service_is_ready():
            return False
        future = self.estop.call_async(SetBool.Request(data=True))
        end, stationary = time.monotonic() + 6, None
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if (future.done() and future.result() is not None and future.result().success
                    and not self.active and (not self.live or (self.tf.get() is not None and not self.tf.moving()))):
                stationary = stationary or time.monotonic()
                if time.monotonic() - stationary >= 1:
                    return True
            else:
                stationary = None
        return False

    def on_pose(self, msg):
        if msg.header.frame_id == 'map':
            self.amcl = time.monotonic()

    def counts(self):
        node = self.node
        names = Counter(name for name, _ in node.get_node_names_and_namespaces())
        move = node.count_publishers(f'/{self.robot}/move_to/_action/status')
        return {'control': names['control_node'], 'adapter': names['repair_rmf_bridge'],
                'move_to': move, 'relay': names['repair_rmf_task_state_relay'],
                'schedule': sum(n for name, n in names.items() if name.startswith('rmf_traffic_schedule'))}

    def issues(self, control):
        counts = self.counts()
        expected = {'control': int(control), 'adapter': 1, 'move_to': 1, 'relay': 1, 'schedule': 1}
        issues = [f'{role} count {counts[role]} expected {number}' for role, number in expected.items()
                  if counts[role] != number]
        if not self.move.server_is_ready():
            issues.append('MoveTo action unavailable')
        if control and (not self.summon.service_is_ready() or not self.estop.service_is_ready()):
            issues.append('Control services unavailable')
        if self.live:
            if self.node.count_publishers('/clock') != 1 or self.tf.get() is None:
                issues.append(f'clock/TF/odometry not fresh ({self.tf.stale_reason()})')
            if not self.nav.server_is_ready():
                issues.append('NavigateToPose unavailable')
        elif self.amcl is None or time.monotonic() - self.amcl > 1.0:
            issues.append('Fake map pose not fresh')
        return issues

    def wait(self, control, commission_log, alive, seconds=60):
        end, stable = time.monotonic() + seconds, None
        while time.monotonic() < end:
            alive()
            rclpy.spin_once(self.node, timeout_sec=0.1)
            counts = self.counts()
            if max(counts.values()) > 1:
                raise RuntimeError(f'Duplicate L1 process or server: {counts}')
            issues = self.issues(control)
            commission = [line for line in commission_log.read_text().splitlines() if 'DIRECT_TASKS ' in line]
            if not commission or 'DIRECT_TASKS enabled' not in commission[-1]:
                issues.append('Adapter not commissioned for Direct requests')
            if issues:
                stable = None
            elif stable is None:
                stable = time.monotonic()
            elif time.monotonic() - stable >= 1:
                return
        raise RuntimeError(f'Preflight timeout: {issues}')


def main():
    from pathlib import Path
    from repair_common.rmf_graph import load

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--common', type=Path, required=True)
    parser.add_argument('--commission-log', type=Path, required=True)
    parser.add_argument('--profile', choices=['fake', 'live'], required=True)
    parser.add_argument('--control', action='store_true')
    args = parser.parse_args()
    policy = load(args.common / 'rmf_policy.yaml')
    rclpy.init()
    node = rclpy.create_node('l1_preflight')
    try:
        checks = Preflight(node, policy['robot_id'], args.profile == 'live', policy)
        checks.wait(args.control, args.commission_log, lambda: None)
        print('L1 preflight PASS', checks.counts())
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
