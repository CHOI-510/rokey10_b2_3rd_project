import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tf2_ros import Buffer

from repair_navigation.drive_gate import DriveGate

rclpy.init()
relay = rclpy.create_node('test_relay', namespace='/drive_gate_cpu')
peer = rclpy.create_node('test_peer', namespace='/drive_gate_cpu')
gate = DriveGate(relay, Buffer(), sensor=False)
mode = peer.create_publisher(String, 'drive_mode', 1)
upstream = peer.create_publisher(Twist, 'cmd_vel_monitored', 1)
received = []
peer.create_subscription(Twist, 'cmd_vel', lambda msg: received.append(msg.linear.x), 10)
command = Twist()
command.linear.x = 0.25

def exercise(value, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        mode.publish(String(data=value))
        upstream.publish(command)
        rclpy.spin_once(relay, timeout_sec=0.01)
        rclpy.spin_once(peer, timeout_sec=0.01)

try:
    exercise('ground_truth:dds', 0.6)
    assert 0.25 in received, received
    assert peer.count_publishers('cmd_vel') == 1
    received.clear()
    exercise('sensor:dds-mismatch', 0.6)
    assert received and received[-1] == 0.0, received
    received.clear()
    exercise('sensor:dds-mismatch', 0.3)
    assert received and set(received) == {0.0}, received
    print('DDS relay matched mode, sole cmd_vel publisher, mismatched mode zero verified')
finally:
    peer.destroy_node()
    relay.destroy_node()
    rclpy.try_shutdown()
