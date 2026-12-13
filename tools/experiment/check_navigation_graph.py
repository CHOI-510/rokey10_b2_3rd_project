"""Check namespaced navigation endpoints on a sourced ROS 2 graph."""

import argparse
from functools import partial
import time

import rclpy
from rclpy.action import get_action_names_and_types
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

from repair_interfaces.msg import SystemStatus


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robots', nargs='+', choices=[f'robot{i}' for i in range(1, 5)])
    parser.add_argument('--sensor', action='store_true')
    parser.add_argument('--control', action='store_true')
    parser.add_argument('--seconds', type=float, default=10)
    args = parser.parse_args()
    if args.seconds <= 0 or len(set(args.robots)) != len(args.robots):
        parser.error('use a positive window and unique robot IDs')

    rclpy.init(args=[])
    node = rclpy.create_node('navigation_graph_validation')
    owners = {}
    registered = set()

    def transforms(topic, message, info):
        for item in message.transforms:
            edge = (topic, item.header.frame_id, item.child_frame_id)
            owners.setdefault(edge, set()).add(bytes(info['publisher_gid']))

    def status(message):
        registered.clear()
        registered.update(robot.robot_id for robot in message.robots)

    try:
        for topic in ['/tf', *(f'/{robot}/tf' for robot in args.robots)]:
            node.create_subscription(
                TFMessage, topic, partial(transforms, topic), qos_profile_sensor_data)
        if args.control:
            node.create_subscription(SystemStatus, '/control/status', status, 10)
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        actions = dict(get_action_names_and_types(node))
        topics = dict(node.get_topic_names_and_types())
        services = dict(node.get_service_names_and_types())
        errors = []
        for robot in args.robots:
            prefix = f'/{robot}'
            expected = [
                (actions, 'move_to', 'repair_interfaces/action/MoveTo'),
                (actions, 'pick_place', 'repair_interfaces/action/PickPlace'),
                (topics, 'amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped'),
            ]
            if args.sensor:
                if (f'{prefix}/tf', 'odom', 'base_link') not in owners:
                    errors.append(f'{prefix}/tf: no observed odom → base_link')
                for suffix in ('imu', 'wheel_states', 'wheel/odom'):
                    if node.count_publishers(f'{prefix}/{suffix}') == 0:
                        errors.append(f'{prefix}/{suffix}: no publisher')
                expected += [
                    (topics, 'imu', 'sensor_msgs/msg/Imu'),
                    (topics, 'wheel_states', 'sensor_msgs/msg/JointState'),
                    (topics, 'wheel/odom', 'nav_msgs/msg/Odometry'),
                    (topics, 'odometry/filtered', 'nav_msgs/msg/Odometry'),
                ]
                count = node.count_publishers(f'{prefix}/odometry/filtered')
                if count != 1:
                    errors.append(f'{prefix}/odometry/filtered has {count} publishers')
            for graph, suffix, msg_type in expected:
                name = f'{prefix}/{suffix}'
                if msg_type not in graph.get(name, []):
                    errors.append(f'{name}: expected {msg_type}')
        if args.control:
            missing = set(args.robots) - registered
            if missing:
                errors.append(f'/control/status: missing robot IDs {sorted(missing)}')
            if 'repair_interfaces/msg/SystemStatus' not in topics.get('/control/status', []):
                errors.append('/control/status: missing SystemStatus')
            if 'repair_interfaces/srv/WorkRequest' not in services.get('/work/request', []):
                errors.append('/work/request: missing WorkRequest')
        for edge, publishers in sorted(owners.items()):
            if len(publishers) > 1:
                errors.append(f'{edge}: {len(publishers)} observed TF publishers')
        print(f'Observed {len(owners)} dynamic TF edges over {args.seconds:g} wall seconds')
        for error in errors:
            print(error)
        return int(bool(errors))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
