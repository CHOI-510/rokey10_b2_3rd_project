"""Opt-in two-robot stationary ROS transport fixture for the passive recorder."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.parse import urlsplit

import pytest


def test_stationary_two_robot_transport(tmp_path):
    if os.environ.get('L2_FAKE_ROS') != '1':
        pytest.skip('requires isolated Jazzy with RMF and repair_interfaces')
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Log
    from rclpy.action import ActionServer, GoalResponse
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from repair_interfaces.action import MoveTo
    from rmf_traffic_msgs.msg import NegotiationNotice
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from wsproto import ConnectionType, WSConnection
    from wsproto.events import AcceptConnection, Request, TextMessage

    assert os.environ['ROS_DOMAIN_ID'] == '164'
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
    directory = tmp_path / 'record'
    ros_home = directory.with_suffix('.ros')
    ros_home.mkdir()
    env = os.environ | {'ROS_HOME': str(ros_home), 'ROS_LOG_DIR': str(ros_home / 'log'),
                        'L2_LOCK_DIR': str(tmp_path)}
    rclpy.init()
    node = rclpy.create_node('a04_static_l2_fixture')
    names = ('robot1', 'robot2')
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    clock = node.create_publisher(Clock, '/clock', 10)
    logs = node.create_publisher(Log, '/rosout', 10)
    notice = node.create_publisher(NegotiationNotice, '/rmf_traffic/negotiation_notice', 10)
    topics = {name: (node.create_publisher(TFMessage, f'/{name}/tf', 10),
                     node.create_publisher(Odometry, f'/{name}/odometry/filtered', 10),
                     node.create_publisher(PoseWithCovarianceStamped, f'/{name}/amcl_pose', latched))
              for name in names}
    actions = [ActionServer(node, MoveTo, f'/{name}/move_to', lambda _: MoveTo.Result(),
                            goal_callback=lambda _: GoalResponse.REJECT) for name in names]
    command = [sys.executable, str(Path(__file__).with_name('run.py')), 'live', str(directory),
               '--seconds', '11', '--robot', 'robot1=.67', '--robot', 'robot2=.67', '--clearance', '.1']
    child = subprocess.Popen(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    connection = None
    try:
        uri = directory / 'server_uri.txt'
        timeout = time.monotonic() + 8
        while not uri.exists() and child.poll() is None and time.monotonic() < timeout:
            time.sleep(.03)
        assert uri.exists(), child.communicate(timeout=3)
        address = urlsplit(uri.read_text().strip())
        connection = socket.create_connection((address.hostname, address.port), timeout=2)
        ws = WSConnection(ConnectionType.CLIENT)
        connection.sendall(ws.send(Request(host=address.netloc, target=address.path)))
        ws.receive_data(connection.recv(8192))
        assert any(isinstance(event, AcceptConnection) for event in ws.events())
        start = time.monotonic()
        last_fleet = -1
        both_ready = False
        robot2_stale = False
        while child.poll() is None and time.monotonic() - start < 15:
            elapsed = time.monotonic() - start
            sim_ns = int((10 + elapsed) * 1e9)
            tick = Clock()
            tick.clock.sec, tick.clock.nanosec = divmod(sim_ns, 10**9)
            clock.publish(tick)
            for index, (name, (tf, odom, amcl)) in enumerate(topics.items()):
                p = PoseWithCovarianceStamped()
                p.header.frame_id, p.header.stamp = 'map', tick.clock
                p.pose.pose.position.x = index * 4.
                p.pose.pose.orientation.w = 1.
                amcl.publish(p)
                transforms = []
                for parent, frame in (('map', 'odom'), ('odom', 'base_link')):
                    edge = TransformStamped()
                    edge.header.frame_id, edge.header.stamp, edge.child_frame_id = parent, tick.clock, frame
                    edge.transform.translation.x = index * 4. if parent == 'map' else 0.
                    edge.transform.rotation.w = 1.
                    transforms.append(edge)
                tf.publish(TFMessage(transforms=transforms))
                if name == 'robot1' or elapsed < 7:
                    message = Odometry()
                    message.header.frame_id, message.child_frame_id = 'odom', 'base_link'
                    message.header.stamp = tick.clock
                    odom.publish(message)
            if int(elapsed) != last_fleet:
                last_fleet = int(elapsed)
                for index, name in enumerate(names):
                    message = Log(name='rmf_traffic_schedule_node_fake',
                                  msg=f'Registered participant [{index}] named [{name}] owned by [repair]')
                    message.stamp.sec, message.stamp.nanosec = divmod(time.time_ns(), 10**9)
                    logs.publish(message)
                notice.publish(NegotiationNotice(conflict_version=1, participants=[0, 1]))
                update = {'type': 'fleet_state_update', 'data': {'name': 'repair', 'robots': {
                    name: {'status': 'idle', 'location': {'map': 'L1', 'x': index * 4., 'y': 0.},
                           'unix_millis_time': sim_ns // 1_000_000, 'commission': {'direct_tasks': True}}
                    for index, name in enumerate(names)}}}
                connection.sendall(ws.send(TextMessage(data=json.dumps(update))))
            snapshot = directory / 'preflight.json'
            if snapshot.exists():
                robots = json.loads(snapshot.read_text())['robots']
                both_ready |= all(robots[name]['status'] == 'PASS' for name in names)
                robot2_stale |= (elapsed > 8 and robots['robot1']['status'] == 'PASS'
                                 and robots['robot2']['status'] == 'UNVERIFIED')
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(.04)
        stdout, stderr = child.communicate(timeout=3)
        assert child.returncode == 2, (stdout, stderr)
        assert both_ready and robot2_stale, (stdout, stderr)
        rows = [json.loads(line) for line in (directory / 'events.jsonl').read_text().splitlines()]
        assert sum(r['kind'] == 'traffic' for r in rows) == 1
        assert any(r['kind'] == 'capture_complete' for r in rows)
        assert not any(r['kind'] == 'action_status' for r in rows)
    finally:
        if child.poll() is None:
            child.kill()
            child.communicate(timeout=3)
        if connection:
            connection.close()
        for action in actions:
            action.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
