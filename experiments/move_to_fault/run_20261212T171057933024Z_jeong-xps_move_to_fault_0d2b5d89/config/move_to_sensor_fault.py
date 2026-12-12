"""Jazzy Action integration with synthetic sensor data and a Fake Nav2 server."""

import argparse
import threading
import time
from types import SimpleNamespace

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import MoveTo
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from repair_navigation.move_to_server import MoveToServer


WHEELS = ['w1', 'w2', 'w3', 'w4']


def wait(predicate, label, timeout=5.0):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError(f'timed out: {label}')


def run(policy):
    rclpy.init(args=['--ros-args', '-r', '__ns:=/fault_trial', '-r', '/tf:=/fault_trial/tf',
                    '-p', 'use_sim_time:=true', '-p', 'sensor_odom:=true',
                    '-p', 'sensor_wheel_names:=[w1,w2,w3,w4]'])
    server = MoveToServer()
    fake = Node('fake_nav', namespace='/fault_trial', use_global_arguments=False)
    client = Node('integration_client', namespace='/fault_trial', use_global_arguments=False)
    state = SimpleNamespace(feed=False, imu=True, command=False, tick=0, accepted=0,
                            cancel=0, ended=0, first_zero=None, fault_at=None)
    finish = threading.Event()
    shutdown = threading.Event()
    velocities = []
    group = ReentrantCallbackGroup()

    def execute(handle):
        state.accepted += 1
        while not shutdown.is_set() and not finish.is_set():
            time.sleep(0.01)
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        state.ended += 1
        return NavigateToPose.Result()

    def cancel(_handle):
        state.cancel += 1
        return CancelResponse.ACCEPT if policy == 'delay' else CancelResponse.REJECT

    action = ActionServer(fake, NavigateToPose, 'navigate_to_pose', execute,
                          cancel_callback=cancel, callback_group=group)
    move = ActionClient(client, MoveTo, 'move_to')
    publishers = {topic: fake.create_publisher(msg, topic, 10) for topic, msg in [
        ('/clock', Clock), ('drive_mode', String), ('imu', Imu), ('wheel_states', JointState),
        ('odometry/filtered', Odometry), ('tf', TFMessage), ('cmd_vel_monitored', Twist)]}

    def feed():
        state.tick += 1
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(state.tick * 25_000_000, 1_000_000_000)
        publishers['/clock'].publish(clock)
        publishers['drive_mode'].publish(String(data='sensor:synthetic'))
        if state.feed:
            stamp = clock.clock
            imu = Imu()
            imu.header.frame_id, imu.header.stamp = 'base_link', stamp
            if state.imu:
                publishers['imu'].publish(imu)
            joint = JointState(name=WHEELS, velocity=[0.0] * 4)
            joint.header.stamp = stamp
            publishers['wheel_states'].publish(joint)
            odom = Odometry(child_frame_id='base_link')
            odom.header.frame_id, odom.header.stamp = 'odom', stamp
            odom.pose.pose.orientation.w = 1.0
            publishers['odometry/filtered'].publish(odom)
            transform = TransformStamped(child_frame_id='base_link')
            transform.header.frame_id, transform.header.stamp = 'map', stamp
            transform.transform.rotation.w = 1.0
            publishers['tf'].publish(TFMessage(transforms=[transform]))
        if state.command:
            command = Twist()
            command.linear.x = 0.25
            publishers['cmd_vel_monitored'].publish(command)

    def receive(msg):
        velocities.append(msg.linear.x)
        if state.fault_at is not None and state.first_zero is None and msg.linear.x == 0.0:
            state.first_zero = time.monotonic()

    fake.create_timer(0.025, feed)
    client.create_subscription(Twist, 'cmd_vel', receive, 10)
    executor = MultiThreadedExecutor(num_threads=6)
    for node in (server, fake, client):
        executor.add_node(node)
    worker = threading.Thread(target=executor.spin)
    worker.start()

    def goal():
        future = move.send_goal_async(MoveTo.Goal(x=1.0))
        wait(future.done, 'MoveTo response')
        return future.result()

    try:
        assert move.wait_for_server(timeout_sec=5.0)
        assert not goal().accepted
        state.feed = True
        time.sleep(0.8)
        first = goal()
        assert first.accepted
        wait(lambda: state.accepted == 1, 'Fake Nav2 goal')
        state.command = True
        wait(lambda: 0.25 in velocities, 'nonzero relay output')

        state.fault_at = time.monotonic()
        state.imu = False
        wait(lambda: state.first_zero is not None, 'relay stop')
        wait(lambda: state.cancel == 1, 'Nav2 cancel request')
        result = first.get_result_async()
        wait(result.done, 'MoveTo aborted result')
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert not result.result().result.success
        assert state.ended == 0

        state.imu = True
        time.sleep(0.65)
        assert not goal().accepted, 'old Nav2 goal still owns mobility'
        sample = len(velocities)
        time.sleep(0.25)
        assert velocities[sample:] and set(velocities[sample:]) == {0.0}
        assert state.accepted == 1

        state.command = False
        finish.set()
        wait(lambda: state.ended == 1, 'Fake Nav2 terminal status')
        time.sleep(0.25)
        finish.clear()
        replacement = goal()
        assert replacement.accepted
        wait(lambda: state.accepted == 2, 'new Fake Nav2 goal')
        finish.set()
        print(f'{policy}: Nav2 cancellation requested, MoveTo aborted, old goal blocked until terminal result')
        print(f'wall_s_fault_to_first_zero={state.first_zero-state.fault_at:.4f}')
    finally:
        shutdown.set()
        executor.shutdown(timeout_sec=5.0)
        worker.join(timeout=5.0)
        action.destroy()
        for node in (client, fake, server):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('policy', choices=['delay', 'reject'])
    run(parser.parse_args().policy)
