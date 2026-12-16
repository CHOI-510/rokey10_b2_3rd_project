"""가짜 비전 서버 → /vision/detect (로봇 4대 공용 1개)
팔 base 앞 0.5 m 지점에 물체가 있다고 답한다 (+ 노이즈).
파라미터: delay (기본 0.5 s), fail_rate (0~1, 재시도 테스트용)
"""
import random
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.srv import Detect

from repair_common import names


class FakeDetect(Node):
    def __init__(self):
        super().__init__('fake_detect_server')
        self.declare_parameter('delay', 0.5)
        self.declare_parameter('fail_rate', 0.0)
        self.create_service(Detect, names.DETECT, self._on_detect, callback_group=ReentrantCallbackGroup())
        self.create_service(Detect, names.DETECT_WORKBENCH_TOOLBOX, self._on_detect,
                            callback_group=ReentrantCallbackGroup())

    def _on_detect(self, req, res):
        time.sleep(self.get_parameter('delay').value)
        if random.random() < self.get_parameter('fail_rate').value:
            self.get_logger().warn(f'[fake] {req.robot_id} {req.item} 인식 실패')
            res.success = False
            return res
        p = PoseStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = names.base_frame(req.robot_id)
        p.pose.position.x = 0.5 + random.uniform(-0.01, 0.01)
        p.pose.position.y = random.uniform(-0.01, 0.01)
        p.pose.position.z = 0.10
        p.pose.orientation.w = 1.0
        res.success, res.pose = True, p
        self.get_logger().info(f'[fake] {req.robot_id} {req.item} 인식')
        return res


def main():
    rclpy.init()
    node = FakeDetect()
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
