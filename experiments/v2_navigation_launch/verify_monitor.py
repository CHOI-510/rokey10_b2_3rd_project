"""Check the real Jazzy monitor's lifecycle and topics without a robot or scan."""

from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import rclpy


def call(node, client, request):
    assert client.wait_for_service(timeout_sec=8), client.srv_name
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    assert future.done(), client.srv_name
    return future.result()


def main():
    config = Path('robotics/repair_navigation/params/escape_collision_monitor.yaml').resolve()
    executable = Path(get_package_prefix('nav2_collision_monitor')) / 'lib/nav2_collision_monitor/collision_monitor'
    rclpy.init()
    node = rclpy.create_node('verify_escape_monitor')
    with subprocess.Popen([
        str(executable), '--ros-args', '-r', '__ns:=/robot1', '-r', '__node:=escape_collision_monitor',
        '-r', '/tf:=tf', '-r', '/tf_static:=tf_static', '--params-file', str(config),
    ]) as process:
        try:
            prefix = '/robot1/escape_collision_monitor'
            change = node.create_client(ChangeState, f'{prefix}/change_state')
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                assert call(node, change, ChangeState.Request(transition=Transition(id=transition))).success
            state = node.create_client(GetState, f'{prefix}/get_state')
            assert call(node, state, GetState.Request()).current_state.id == State.PRIMARY_STATE_ACTIVE
            name = 'escape_collision_monitor'
            publishers = dict(node.get_publisher_names_and_types_by_node(name, '/robot1'))
            subscriptions = dict(node.get_subscriber_names_and_types_by_node(name, '/robot1'))
            assert '/robot1/cmd_vel_escape_monitored' in publishers
            assert '/robot1/escape_collision_monitor_state' in publishers
            assert '/robot1/cmd_vel' not in publishers
            assert '/robot1/collision_monitor_state' not in publishers
            for topic in ('cmd_vel_escape', 'scan', 'tf', 'tf_static'):
                assert f'/robot1/{topic}' in subscriptions
            print('ACTIVE: isolated command, state, scan and TF topics verified', flush=True)
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
