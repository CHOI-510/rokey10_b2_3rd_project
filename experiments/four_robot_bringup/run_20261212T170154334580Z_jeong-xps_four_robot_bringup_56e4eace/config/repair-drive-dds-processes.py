"""Two ROS processes test the mode heartbeat and sole final command publisher."""
import multiprocessing
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tf2_ros import Buffer

from repair_navigation.drive_gate import DriveGate


def run_relay(namespace, stop):
    rclpy.init()
    node = rclpy.create_node('relay', namespace=namespace)
    gate = DriveGate(node, Buffer(), sensor=False)
    try:
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        gate.end()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    context = multiprocessing.get_context('spawn')
    namespace = f'/drive_gate_interprocess_{os.getpid()}'
    stop = context.Event()
    relay = context.Process(target=run_relay, args=(namespace, stop))
    relay.start()
    rclpy.init()
    peer = rclpy.create_node('peer', namespace=namespace)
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
            rclpy.spin_once(peer, timeout_sec=0.02)

    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and upstream.get_subscription_count() == 0:
            rclpy.spin_once(peer, timeout_sec=0.1)
        exercise('ground_truth:test', 1.0)
        assert 0.25 in received, received
        assert peer.count_publishers('cmd_vel') == 1
        received.clear()
        exercise('sensor:wrong', 0.5)
        received.clear()
        exercise('sensor:wrong', 0.4)
        assert received and set(received) == {0.0}, received
        print('Separate ROS processes verified matching relay and mismatched drive stop')
    finally:
        stop.set()
        relay.join(timeout=3.0)
        if relay.is_alive():
            relay.terminate()
            relay.join()
        peer.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
