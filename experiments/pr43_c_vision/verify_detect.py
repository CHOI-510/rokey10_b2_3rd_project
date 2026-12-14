"""Exercise DDS Detect with synthetic camera packets and injected classification."""
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_common import names
from repair_interfaces.srv import Detect
from repair_vision.detect_server import DetectServer
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage


class Camera(Node):
    def __init__(self, robot):
        super().__init__(f'{robot}_synthetic_camera')
        self.source = names.ISAAC_WRIST_OPTICAL
        self.enabled = False
        self.rgb = self.create_publisher(Image, names.ns(robot, names.ISAAC_WRIST_RGB), 5)
        self.depth = self.create_publisher(Image, names.ns(robot, names.ISAAC_WRIST_DEPTH), 5)
        self.info = self.create_publisher(CameraInfo, names.ns(robot, names.ISAAC_WRIST_INFO), 5)
        self.tf = self.create_publisher(TFMessage, names.ns(robot, 'tf'), 5)
        self.create_timer(0.05, self.tick)

    def tick(self):
        if not self.enabled:
            return
        stamp = self.get_clock().now().to_msg()
        rgb = Image(height=8, width=8, encoding='rgb8', step=24, data=bytes(192))
        rgb.header.frame_id = self.source
        rgb.header.stamp = stamp
        depth = Image(height=8, width=8, encoding='32FC1', step=32,
                      data=np.ones((8, 8), dtype='<f4').tobytes())
        info = CameraInfo(height=8, width=8, k=[10., 0., 3.5, 0., 10., 3.5, 0., 0., 1.])
        depth.header = info.header = rgb.header
        tf = TransformStamped(child_frame_id=names.ISAAC_WRIST_OPTICAL)
        tf.header.frame_id = 'base_link'
        tf.header.stamp = stamp
        tf.transform.translation.x = 0.25
        tf.transform.rotation.w = 1.0
        self.tf.publish(TFMessage(transforms=[tf]))
        self.rgb.publish(rgb)
        self.depth.publish(depth)
        self.info.publish(info)


def predictor(rgb, label):
    return np.full(rgb.shape[:2], label == names.TOOL_SET_A, dtype=bool)


def main():
    rclpy.init(args=['--ros-args', '-p', 'snapshot_timeout_s:=0.8'])
    server = DetectServer(predictor)
    robot1 = Camera('robot1')
    robot1.enabled = True
    robot2 = Camera('robot2')
    client = robot1.create_client(Detect, names.DETECT)
    executor = MultiThreadedExecutor(num_threads=4)
    for node in (server, robot1, robot2):
        executor.add_node(node)

    def request(robot, item):
        response = client.call_async(Detect.Request(robot_id=robot, item=item))
        deadline = monotonic() + 4
        while not response.done() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        return response.result()

    try:
        result = request('robot1', names.TOOL_SET_A)
        assert result.success and result.pose.header.frame_id == 'robot1/base_link'
        assert abs(result.pose.pose.position.x - 0.25) < 1e-6
        assert abs(result.pose.pose.position.z - 1.0) < 1e-6
        assert result.pose.header.stamp.sec > 0
        assert abs(np.hypot(result.pose.pose.orientation.z, result.pose.pose.orientation.w) - 1) < 1e-6
        assert not request('robot1', names.TOOL_SET_B).success
        assert not request('robot2', names.TOOL_SET_A).success
        robot2.enabled = True
        robot2.source = 'wrong_camera'
        assert not request('robot2', names.TOOL_SET_A).success
        robot2.source = names.ISAAC_WRIST_OPTICAL
        assert request('robot2', names.TOOL_SET_A).pose.header.frame_id == 'robot2/base_link'
        print('PASS DDS: 2 valid namespaces; rejected unidentified item, missing robot stream, incorrect optical frame')
    finally:
        executor.shutdown()
        for node in (server, robot1, robot2):
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
