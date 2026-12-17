import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

rclpy.init()
node = Node('pr112_stable_probe')
data = {}
def stamp(value):
    return value.sec + value.nanosec / 1e9
def receive_clock(msg):
    data.setdefault('clock_sim_s', []).append(stamp(msg.clock))
def receive_scan(msg):
    if msg.header.frame_id == 'laser' and any(math.isfinite(x) for x in msg.ranges):
        data.setdefault('scan_sim_s', []).append(stamp(msg.header.stamp))
        data['scan_beams'] = len(msg.ranges)
def receive_odom(msg):
    if msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link':
        data.setdefault('odom_sim_s', []).append(stamp(msg.header.stamp))
        data['odom_xy_m'] = [msg.pose.pose.position.x, msg.pose.pose.position.y]
def receive_tf(msg):
    for transform in msg.transforms:
        if transform.header.frame_id == 'base_link' and transform.child_frame_id == 'laser':
            data['base_to_laser'] = True
qos = qos_profile_sensor_data
for cls, topic, handler in [(Clock, '/clock', receive_clock), (LaserScan, '/robot1/scan', receive_scan),
                            (Odometry, '/robot1/odom', receive_odom),
                            (TFMessage, '/robot1/tf_static', receive_tf)]:
    profile = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL) if cls is TFMessage else qos
    node.create_subscription(cls, topic, handler, profile)
deadline = time.monotonic() + 75
required = ['clock_sim_s', 'scan_sim_s', 'odom_sim_s']
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
    if all(len(data.get(key, [])) >= 3 and data[key][-1] > data[key][0] for key in required):
        for key in required:
            data[key] = data[key][:3]
        print(json.dumps(data, indent=2))
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(0)
print(json.dumps({key: value[-3:] if isinstance(value, list) else value for key, value in data.items()}, indent=2))
node.destroy_node()
rclpy.shutdown()
raise SystemExit(1)
