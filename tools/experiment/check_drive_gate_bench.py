"""Use real DDS command topics around a committed DriveGate, with synthetic TF/sensors."""

import argparse
import importlib.util
import time
import threading

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from repair_interfaces.action import MoveTo
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String


class BenchTransforms:
    def __init__(self, node):
        self.node = node

    def lookup_transform(self, *_):
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.transform.rotation.w = 1.0
        return transform


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('case', choices=['imu', 'wheel_states', 'ground_truth', 'mismatch', 'action'])
    args = parser.parse_args()
    namespace = '/drive_gate_validation'
    names = ['fl', 'fr', 'rl', 'rr']
    action = args.case == 'action'
    sensor = args.case != 'ground_truth'
    ros_args = []
    if action:
        ros_args = ['--ros-args', '-r', f'__ns:={namespace}',
                    '-p', 'sensor_odom:=true',
                    '-p', f'sensor_wheel_names:={names}']
    rclpy.init(args=ros_args)
    probe = rclpy.create_node('probe', namespace=namespace)
    nav_started = threading.Event()
    nav_cancel_seen = threading.Event()
    allow_nav_finish = threading.Event()
    ending = threading.Event()
    executor = thread = nav_node = nav_server = client = None

    if action:
        from repair_navigation.move_to_server import MoveToServer

        gate_node = MoveToServer()
        gate = gate_node._gate
        gate.buffer = BenchTransforms(gate_node)
        nav_node = rclpy.create_node('nav2_stub', namespace=namespace)

        def navigate(goal):
            nav_started.set()
            while not ending.is_set():
                if goal.is_cancel_requested:
                    nav_cancel_seen.set()
                    if allow_nav_finish.is_set():
                        goal.canceled()
                        return NavigateToPose.Result()
                time.sleep(0.01)
            goal.abort()
            return NavigateToPose.Result()

        nav_server = ActionServer(nav_node, NavigateToPose, 'navigate_to_pose', navigate,
                                  callback_group=ReentrantCallbackGroup(),
                                  cancel_callback=lambda _: CancelResponse.ACCEPT)
        executor = MultiThreadedExecutor(num_threads=6)
        executor.add_node(gate_node)
        executor.add_node(nav_node)
        thread = threading.Thread(target=executor.spin)
        thread.start()
        client = ActionClient(probe, MoveTo, 'move_to')
    else:
        spec = importlib.util.spec_from_file_location('candidate_drive_gate', args.source)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        gate_node = rclpy.create_node('gate', namespace=namespace, parameter_overrides=[
            Parameter('sensor_wheel_names', value=names),
        ])
        gate = module.DriveGate(gate_node, BenchTransforms(gate_node), sensor)
    imu_pub = probe.create_publisher(Imu, 'imu', 10)
    wheel_pub = probe.create_publisher(JointState, 'wheel_states', 10)
    odom_pub = probe.create_publisher(Odometry, 'odometry/filtered', 10)
    mode_pub = probe.create_publisher(String, 'drive_mode', 10)
    input_pub = probe.create_publisher(Twist, 'cmd_vel_monitored', 10)
    output = []
    probe.create_subscription(Twist, 'cmd_vel', lambda msg: output.append(msg.linear.x), 100)

    def step(cut=None):
        stamp = probe.get_clock().now().to_msg()
        mode_pub.publish(String(data='sensor:test' if sensor and args.case != 'mismatch'
                                else 'ground_truth:test'))
        if sensor:
            if cut != 'imu':
                imu = Imu()
                imu.header.stamp, imu.header.frame_id = stamp, 'base_link'
                imu_pub.publish(imu)
            if cut != 'wheel_states':
                wheels = JointState()
                wheels.header.stamp, wheels.name, wheels.velocity = stamp, names, [1.0] * 4
                wheel_pub.publish(wheels)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)
        if not action:
            for _ in range(8):
                rclpy.spin_once(gate_node, timeout_sec=0.002)
        msg = Twist()
        msg.linear.x = 0.25
        input_pub.publish(msg)
        for _ in range(3):
            if not action:
                rclpy.spin_once(gate_node, timeout_sec=0.002)
            rclpy.spin_once(probe, timeout_sec=0.002)

    def drive(seconds, cut=None):
        start = time.monotonic()
        commands = 0
        while time.monotonic() - start < seconds:
            step(cut)
            commands += 1
        return commands

    def until(predicate, cut=None):
        deadline = time.monotonic() + 5
        while not predicate():
            assert time.monotonic() < deadline, 'bench event timed out'
            step(cut)

    try:
        drive(0.75)
        if args.case == 'mismatch':
            assert not gate.begin() and output and all(speed == 0.0 for speed in output)
            print('ROS sensor mode rejected Isaac ground_truth heartbeat; final output stayed zero')
            return
        if action:
            until(client.server_is_ready)
            sent = client.send_goal_async(MoveTo.Goal(x=1.0))
            until(sent.done)
            handle = sent.result()
            assert handle.accepted
            result = handle.get_result_async()
            until(nav_started.is_set)
        else:
            assert gate.begin()
        output.clear()
        drive(0.35)
        assert len(output) >= 3 and all(speed == 0.25 for speed in output), output
        if sensor:
            cut = 'imu' if action else args.case
            drive(gate.timeout + 0.08, cut)
            output.clear()
            commands = drive(0.8, cut)
            assert commands >= 3 and len(output) >= 3 and all(speed == 0.0 for speed in output), output
            print(f'{cut} cut: {commands} input commands over ≥0.8 wall s; '
                  f'{len(output)} final zero commands with zero nonzero output')
            output.clear()
            drive(0.4)
            assert output and all(speed == 0.0 for speed in output)
            if action:
                until(result.done)
                until(nav_cancel_seen.is_set)
                assert result.result().status == GoalStatus.STATUS_ABORTED
                assert not result.result().result.success
                retry = client.send_goal_async(MoveTo.Goal(x=2.0))
                until(retry.done)
                assert not retry.result().accepted, 'previous Nav2 termination not confirmed'
                allow_nav_finish.set()
                drive(0.3)
                assert all(speed == 0.0 for speed in output)
                next_goal = client.send_goal_async(MoveTo.Goal(x=3.0))
                until(next_goal.done)
                assert next_goal.result().accepted
                print('MoveTo aborted; Nav2 cancel received; restored inputs never resumed old goal')
            else:
                gate.end()
                drive(0.2)
                assert gate.begin()
            output.clear()
            drive(0.3)
            assert any(speed == 0.25 for speed in output)
        else:
            print('Ground Truth relayed 0.25 m/s with matching mode and no IMU or wheel inputs')
    finally:
        ending.set()
        if executor is not None:
            executor.shutdown()
            thread.join()
            nav_server.destroy()
            nav_node.destroy_node()
        probe.destroy_node()
        gate_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
