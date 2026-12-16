#!/usr/bin/env python3
"""Inspect an already-running V2 session without sending motion or changing ownership."""

import argparse
from collections import Counter
from functools import partial
import json
import math
from pathlib import Path
import time

from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from vision_msgs.msg import Detection2DArray
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'repair_common/config'


def stamped(message):
    return message.header.stamp.sec + message.header.stamp.nanosec / 1e9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robots', nargs='+')
    parser.add_argument('--sensor', action='store_true')
    parser.add_argument('--vision', action='store_true')
    parser.add_argument('--rgbd', action='store_true', help='Require vision depth, CameraInfo and optical TF')
    parser.add_argument('--escape', action='store_true')
    parser.add_argument('--cctv', action='store_true')
    parser.add_argument('--seconds', type=float, default=12)
    parser.add_argument('--max-wall-age', type=float, default=2.0)
    parser.add_argument('--max-vision-age', type=float, default=1.0)
    parser.add_argument('--max-sensor-age', type=float, default=0.35)
    args = parser.parse_args()
    known = yaml.safe_load((CONFIG / 'robots.yaml').read_text())['robots']
    if (set(args.robots) - known.keys() or len(args.robots) != len(set(args.robots))
            or not all(math.isfinite(value) and value > 0 for value in
                       (args.seconds, args.max_wall_age, args.max_vision_age, args.max_sensor_age))):
        parser.error('give unique configured robot IDs and positive time windows')
    if args.escape and (args.robots != ['robot1'] or not args.sensor):
        parser.error('--escape expects isolated robot1 with --sensor')

    rclpy.init(args=[])
    node = rclpy.create_node('training_handoff_check')
    measurements, requests, topic_types = {}, {}, {}
    buffers = {robot: Buffer() for robot in args.robots}
    clock = None
    clock_advanced = None
    checks = []
    try:
        def sample(topic, message):
            measurements[topic] = (time.monotonic(), message)

        def on_clock(message):
            nonlocal clock, clock_advanced
            current = message.clock.sec + message.clock.nanosec / 1e9
            if clock != current:
                clock_advanced = time.monotonic()
            clock = current

        def on_tf(robot, static, message, info):
            store = buffers[robot].set_transform_static if static else buffers[robot].set_transform
            for transform in message.transforms:
                store(transform, str(info['publisher_gid']))

        def watch(topic, message_type):
            topic_types[topic] = message_type
            node.create_subscription(message_type, topic, partial(sample, topic), qos_profile_sensor_data)

        def request(path, service_type):
            requests[path] = (node.create_client(service_type, path), service_type.Request(), None)

        node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot in args.robots:
            prefix = f'/{robot}'
            node.create_subscription(TFMessage, f'{prefix}/tf', partial(on_tf, robot, False),
                                     qos_profile_sensor_data)
            node.create_subscription(TFMessage, f'{prefix}/tf_static', partial(on_tf, robot, True),
                                     static_qos)
            watch(f'{prefix}/arm_readiness', String)
            request(f'{prefix}/move_to_server/drive_ready', Trigger)
            lifecycle = ['controller_server', 'planner_server', 'bt_navigator', 'collision_monitor']
            if args.escape:
                lifecycle.append('escape_collision_monitor')
            for name in lifecycle:
                request(f'{prefix}/{name}/get_state', GetState)
            if args.sensor:
                for suffix, kind in [('imu', Imu), ('wheel_states', JointState),
                                     ('odometry/filtered', Odometry)]:
                    watch(f'{prefix}/{suffix}', kind)
            if args.vision or args.rgbd:
                watch(f'{prefix}/nav_cam/rgb', Image)
                watch(f'{prefix}/nav_cam/detections', Detection2DArray)
            if args.rgbd:
                watch(f'{prefix}/nav_cam/depth', Image)
                watch(f'{prefix}/nav_cam/camera_info', CameraInfo)
        if args.cctv:
            for camera in yaml.safe_load((CONFIG / 'cctv.yaml').read_text())['cameras']:
                watch(camera['topic'], Image)

        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            for path, (client, query, future) in requests.items():
                if future is None and client.service_is_ready():
                    requests[path] = (client, query, client.call_async(query))
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0, deadline - time.monotonic())))

        def check(ok, name, details):
            checks.append(bool(ok))
            print(f'{"PASS" if ok else "FAIL"} {name}: {details}')

        now = time.monotonic()
        check(clock_advanced is not None and now - clock_advanced <= args.max_wall_age
              and clock > 0, '/clock', f'sim_s={clock}')
        for path, (_, _, future) in requests.items():
            response = future.result() if future and future.done() and not future.exception() else None
            if response is None:
                check(False, path, 'no response')
            elif isinstance(response, Trigger.Response):
                check(response.success, path, response.message)
            else:
                check(response.current_state.id == 3, path, response.current_state.label)
        for topic in topic_types:
            entry = measurements.get(topic)
            if entry is None:
                check(False, topic, 'no compatible sample')
                continue
            received, message = entry
            age = now - received
            ok = age <= args.max_wall_age
            details = f'wall_receipt_age_s={age:.3f}'
            if '/nav_cam/' in topic:
                source_age = clock - stamped(message) if clock is not None else math.inf
                ok &= stamped(message) > 0 and -0.05 <= source_age <= args.max_vision_age
                details += f' sim_stamp_age_s={source_age:.3f} frame={message.header.frame_id}'
                if isinstance(message, CameraInfo):
                    ok &= bool(message.width and message.height and message.k[0] > 0 and message.k[4] > 0)
                if isinstance(message, Detection2DArray):
                    details += f' detections={len(message.detections)}'
            if isinstance(message, (Imu, JointState, Odometry)):
                source_age = clock - stamped(message) if clock is not None else math.inf
                ok &= age <= args.max_sensor_age and stamped(message) > 0
                ok &= -0.05 <= source_age <= args.max_sensor_age
                details += f' sim_stamp_age_s={source_age:.3f}'
            if topic.endswith('/arm_readiness'):
                try:
                    state = json.loads(message.data)
                    ok &= (state['robot'] == topic.split('/')[1] and state['stowed'] is True
                           and state['busy'] is False and state['load'] == 'empty')
                    details += f' stowed={state["stowed"]} busy={state["busy"]} load={state["load"]}'
                except (TypeError, ValueError, KeyError):
                    ok = False
                    details += ' invalid arm readiness payload'
            check(ok, topic, details)

        names = Counter(node.get_node_names_and_namespaces())
        for robot in args.robots:
            prefix = f'/{robot}'
            duplicates = [name for (name, ns), count in names.items() if ns == prefix and count > 1]
            check(not duplicates, prefix, f'duplicate node names={duplicates}')
            expected = {'cmd_vel': 'move_to_server', 'cmd_vel_monitored': 'collision_monitor'}
            if args.escape:
                expected['cmd_vel_escape_monitored'] = 'escape_collision_monitor'
            for suffix, owner in expected.items():
                topic = f'{prefix}/{suffix}'
                endpoints = node.get_publishers_info_by_topic(topic)
                publishers = [(item.node_namespace, item.node_name) for item in endpoints]
                check(publishers == [(prefix, owner)], topic, f'publishers={publishers}')
            pairs = [('map', 'base_link')]
            if args.rgbd:
                pairs.append(('base_link', 'nav_camera_optical_frame'))
                rgb, depth, info = (measurements.get(f'{prefix}/nav_cam/{kind}')
                                    for kind in ('rgb', 'depth', 'camera_info'))
                if rgb and depth and info:
                    images = [entry[1] for entry in (rgb, depth, info)]
                    aligned = len({(item.width, item.height, item.header.frame_id) for item in images}) == 1
                    check(aligned, f'{prefix}/nav_cam geometry', 'RGB/depth/CameraInfo frame and dimensions')
            for target, source in pairs:
                try:
                    transform = buffers[robot].lookup_transform(target, source, Time())
                    check(True, f'{prefix}/tf {target} <- {source}', f'stamp_s={stamped(transform):.3f}')
                except TransformException as error:
                    check(False, f'{prefix}/tf {target} <- {source}', str(error))
        return int(not all(checks))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
