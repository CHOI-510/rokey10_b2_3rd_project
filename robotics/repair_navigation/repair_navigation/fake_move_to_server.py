"""가짜 주행 서버 (Isaac · Nav2 없이 관제 테스트용).

로봇 namespace 안에서 뜬다 → /robotN/move_to (MoveTo) · /robotN/amcl_pose 발행
목표까지 직선으로 speed m/s 로 움직이는 척하며 위치를 10 Hz 로 발행한다.
파라미터: speed (기본 0.8), fail_rate (0~1, 실패 테스트용)
"""
import math
import random
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import MoveTo

from repair_common import names
from repair_common.config_loader import load_locations, load_robots, location_xyyaw


from .move_to_mode import MOVE_TO_MODES


class FakeMoveTo(Node):
    def __init__(self):
        super().__init__('fake_move_to_server')
        self.declare_parameter('speed', 0.8)
        self.declare_parameter('fail_rate', 0.0)

        rid = self.get_namespace().strip('/')
        home = load_robots()['robots'].get(rid, {}).get('home')
        self.x, self.y, self.yaw = location_xyyaw(load_locations(), home) if home else (0.0, 0.0, 0.0)

        cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(PoseWithCovarianceStamped, names.ROBOT_POSE, 10)
        self.create_timer(0.1, self._publish, callback_group=cb)
        self._server = ActionServer(
            self, MoveTo, names.MOVE_TO, execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info(f'[fake] {rid} move_to 준비 · 시작 위치 {home}')

    def _on_goal(self, goal):
        self.get_logger().info(f'[fake] MoveTo goal mode={goal.mode!r} x={goal.x:.2f} y={goal.y:.2f}')
        return GoalResponse.ACCEPT if goal.mode in MOVE_TO_MODES else GoalResponse.REJECT

    def _publish(self):
        m = PoseWithCovarianceStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.pose.position.x = self.x
        m.pose.pose.position.y = self.y
        m.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        self.pub.publish(m)

    def _execute(self, gh):
        g = gh.request
        res = MoveTo.Result()
        speed = max(0.05, self.get_parameter('speed').value)
        sx, sy = self.x, self.y
        dist = math.hypot(g.x - sx, g.y - sy)
        if dist > 1e-3:
            self.yaw = math.atan2(g.y - sy, g.x - sx)
        steps = max(1, int(dist / speed / 0.1))
        for k in range(1, steps + 1):
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            t = k / steps
            self.x, self.y = sx + (g.x - sx) * t, sy + (g.y - sy) * t
            time.sleep(0.1)
        self.yaw = g.yaw
        if random.random() < self.get_parameter('fail_rate').value:
            self.get_logger().warn('[fake] 이동 실패 (fail_rate)')
            gh.abort()
            return res
        gh.succeed()
        res.success = True
        return res


def main():
    rclpy.init()
    node = FakeMoveTo()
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
