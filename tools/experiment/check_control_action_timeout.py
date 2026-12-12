"""Prove that a timed-out control MoveTo request sends a real ROS cancel."""

import threading
import time
from types import SimpleNamespace

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from repair_common.config_loader import load_locations, load_robots
from repair_control.clients import RobotHandle
from repair_interfaces.action import MoveTo


def main():
    rclpy.init(args=[])
    node = rclpy.create_node('control_timeout_probe')
    node.events = SimpleNamespace(error=lambda msg, **_: print(msg, flush=True))
    group = ReentrantCallbackGroup()
    canceled = threading.Event()
    stopping = threading.Event()

    def execute(goal):
        while not stopping.is_set():
            if goal.is_cancel_requested:
                goal.canceled()
                canceled.set()
                return MoveTo.Result(success=False)
            time.sleep(0.02)
        goal.abort()
        return MoveTo.Result(success=False)

    server = ActionServer(node, MoveTo, '/timeout_probe/move_to', execute,
                          cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
    handle = RobotHandle(node, 'timeout_probe', load_robots()['robots']['robot1'],
                         load_locations(), group)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin)
    spin_thread.start()
    try:
        start = time.monotonic()
        assert not handle.move_to('stock', timeout=0.35)
        elapsed = time.monotonic() - start
        assert handle.last_message == 'no_result'
        assert canceled.wait(3), 'ActionServer did not see the cancel request'
        print(f'0.35 s client timeout; returned after {elapsed:.3f} wall s; server canceled')
    finally:
        stopping.set()
        executor.shutdown()
        spin_thread.join()
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
