"""가짜 팔 서버. 로봇 namespace 안에서 뜬다 → /robotN/pick_place
duration 초 기다린 뒤 성공. 파라미터: duration (기본 2.0), fail_rate (0~1)
"""
import random
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import PickPlace

from repair_common import names


class FakePickPlace(Node):
    def __init__(self):
        super().__init__('fake_pick_place_server')
        self.declare_parameter('duration', 2.0)
        self.declare_parameter('fail_rate', 0.0)
        self._server = ActionServer(
            self, PickPlace, names.PICK_PLACE, execute_callback=self._execute,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def _execute(self, gh):
        g = gh.request
        res = PickPlace.Result()
        what = f'PICK {g.item} @ {g.pose.header.frame_id}' if g.mode == PickPlace.Goal.PICK \
            else f'PLACE {g.item} → {g.preset}'
        self.get_logger().info(f'[fake] {what}')
        end = time.monotonic() + self.get_parameter('duration').value
        while time.monotonic() < end:
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            time.sleep(0.05)
        if random.random() < self.get_parameter('fail_rate').value:
            self.get_logger().warn(f'[fake] {what} 실패 (fail_rate)')
            gh.abort()
            return res
        gh.succeed()
        res.success = True
        return res


def main():
    rclpy.init()
    node = FakePickPlace()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
