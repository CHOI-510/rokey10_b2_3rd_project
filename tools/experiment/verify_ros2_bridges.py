#!/usr/bin/env python3
"""시험 하네스 · 가짜 Detect/직결 주행 · 통합 합격 근거 아님.

ROS 2 Jazzy DDS 통합 검증:
1. DetectServer(/vision/detect): 스냅샷 RGB + Depth + CameraInfo + /robot1/tf 수신 → base_link 3D 좌표 변환 검증
2. CooperativeBridgeServer(/cooperative_transport): Mock Isaac(/coop_cmd ↔ /coop_result)와 연동해
   lift_1 운반 성공, lift_2 미검증 경로 차단 및 취소 시 양쪽 정지 확인(STOPPING) 프로토콜 검증
"""
import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from repair_interfaces.action import CooperativeTransport
from repair_interfaces.srv import Detect
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from repair_common import names
from repair_manipulator.cooperative_bridge_server import CooperativeBridgeServer
from repair_vision.detect_server import DetectServer


def fake_seg13_predictor(rgb, cls, **_kwargs):
    assert rgb.shape == (120, 160, 3) and rgb.dtype == np.uint8
    assert cls in ('spanner', 'drill', 'socket_wrench', 'front_bumper')
    mask = np.zeros((120, 160), dtype=bool)
    mask[50:70, 70:90] = True
    return mask, 0.94, {'mock_cls': cls}


class MockIsaacHarness(Node):
    def __init__(self):
        super().__init__('mock_isaac_harness')
        tf_static_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.pub_rgb = self.create_publisher(Image, '/robot1/wrist_cam/rgb', 5)
        self.pub_depth = self.create_publisher(Image, '/robot1/wrist_cam/depth', 5)
        self.pub_info = self.create_publisher(CameraInfo, '/robot1/wrist_cam/camera_info', 5)
        self.pub_tf_static = self.create_publisher(TFMessage, '/robot1/tf_static', tf_static_qos)

        self.pub_coop_res = self.create_publisher(String, names.COOP_RESULT, 20)
        self.create_subscription(String, names.COOP_CMD, self._on_coop_cmd, 10)
        self.detect_client = self.create_client(Detect, names.DETECT)
        self.coop_client = ActionClient(self, CooperativeTransport, names.COOPERATIVE_TRANSPORT)

        self._stopped_cids = set()
        self._publish_static_tf()
        self.create_timer(0.08, self._publish_camera_if_subscribed)

    def _publish_static_tf(self):
        tf = TransformStamped()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'd455_camera_optical_frame'
        tf.transform.translation.x = 0.35
        tf.transform.translation.y = 0.10
        tf.transform.translation.z = 0.95
        tf.transform.rotation.w = 1.0
        self.pub_tf_static.publish(TFMessage(transforms=[tf]))

    def _publish_camera_if_subscribed(self):
        if self.pub_rgb.get_subscription_count() == 0:
            return
        h, w = 120, 160
        rgb = np.full((h, w, 3), 120, dtype=np.uint8)
        depth = np.full((h, w), 0.50, dtype=np.float32)

        rgb_msg = Image()
        rgb_msg.header.frame_id = 'd455_camera_optical_frame'
        rgb_msg.height, rgb_msg.width = h, w
        rgb_msg.encoding = 'rgb8'
        rgb_msg.step = w * 3
        rgb_msg.data = rgb.tobytes()

        depth_msg = Image()
        depth_msg.header = rgb_msg.header
        depth_msg.height, depth_msg.width = h, w
        depth_msg.encoding = '32FC1'
        depth_msg.step = w * 4
        depth_msg.data = depth.tobytes()

        info_msg = CameraInfo()
        info_msg.header = rgb_msg.header
        info_msg.height, info_msg.width = h, w
        info_msg.k = [200.0, 0.0, 80.0, 0.0, 200.0, 60.0, 0.0, 0.0, 1.0]

        self.pub_rgb.publish(rgb_msg)
        self.pub_depth.publish(depth_msg)
        self.pub_info.publish(info_msg)

    def _on_coop_cmd(self, msg: String):
        parts = msg.data.strip().split()
        cid = parts[0]
        if parts[1] == 'stop':
            self._stopped_cids.add(cid)
            return
        if parts[1] == 'start':
            threading.Thread(target=self._simulate_coop, args=(cid, parts[6]), daemon=True).start()

    def _simulate_coop(self, cid: str, receiving: str):
        for ph in (1, 2, 3, 4, 5):
            if cid in self._stopped_cids:
                self.pub_coop_res.publish(String(data=f'{cid} phase 6 1 1'))
                time.sleep(0.05)
                at_pickup = 1 if ph <= 1 else 0
                self.pub_coop_res.publish(String(data=f'{cid} fail 1 1 0 {at_pickup} 취소 정지 확인'))
                return
            self.pub_coop_res.publish(String(data=f'{cid} phase {ph} 0 0'))
            time.sleep(0.08)
        self.pub_coop_res.publish(String(data=f'{cid} ok 1 1 1 0 {receiving} 안착 완료'))


def main():
    rclpy.init()
    detect_node = DetectServer(predict_fn=fake_seg13_predictor)
    coop_node = CooperativeBridgeServer()
    harness = MockIsaacHarness()

    ex = MultiThreadedExecutor(num_threads=8)
    for n in (detect_node, coop_node, harness):
        ex.add_node(n)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    try:
        assert harness.detect_client.wait_for_service(timeout_sec=5.0)
        assert harness.coop_client.wait_for_server(timeout_sec=5.0)

        # 1) 3종 공구 Detect.srv 검증
        for item in ('wrench', 'driver', 'socket_wrench'):
            req = Detect.Request(robot_id='robot1', item=item)
            fut = harness.detect_client.call_async(req)
            deadline = time.monotonic() + 5.0
            while not fut.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            assert fut.done(), f'{item} Detect 타임아웃'
            res = fut.result()
            assert res.success, f'{item} Detect 실패'
            assert res.pose.header.frame_id == 'robot1/base_link'
            assert math.isclose(res.pose.pose.position.z, 0.95 + 0.50, abs_tol=0.02), res.pose.pose.position

        # 2) lift_1_tray 운반 성공 및 lift_2_tray 출발 전 차단
        for idx, recv in enumerate(('lift_1_tray', 'lift_2_tray'), start=1):
            phases = []
            goal = CooperativeTransport.Goal(
                task_id=f'T00{idx}',
                leader_id='robot1',
                follower_id='robot2',
                pickup_location='coop_stage_leader',
                receiving_location=recv,
                leader_home='charge_A',
                follower_home='charge_B',
            )
            send_fut = harness.coop_client.send_goal_async(
                goal, feedback_callback=lambda m, acc=phases: acc.append(m.feedback.phase),
            )
            while not send_fut.done():
                time.sleep(0.02)
            gh = send_fut.result()
            assert gh.accepted
            res_fut = gh.get_result_async()
            while not res_fut.done():
                time.sleep(0.02)
            wrapped = res_fut.result()
            if recv == 'lift_2_tray':
                assert wrapped.status == GoalStatus.STATUS_ABORTED
                assert '잠금 구역 미검증' in wrapped.result.message
                assert not phases and wrapped.result.stock_at_pickup
                continue
            assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
            assert wrapped.result.success and wrapped.result.leader_stopped and wrapped.result.follower_stopped
            assert wrapped.result.returned_home and not wrapped.result.stock_at_pickup
            assert phases == [1, 2, 3, 4, 5], f'예상 밖 피드백 순서: {phases}'

        # 3) 협동 운반 중 취소 → 양쪽 정지 확인 검증
        goal_c = CooperativeTransport.Goal(
            task_id='T009',
            leader_id='robot1',
            follower_id='robot2',
            pickup_location='coop_stage_leader',
            receiving_location='lift_1_tray',
            leader_home='charge_A',
            follower_home='charge_B',
        )
        gh_c = harness.coop_client.send_goal_async(goal_c)
        while not gh_c.done():
            time.sleep(0.02)
        handle_c = gh_c.result()
        time.sleep(0.10)
        cancel_fut = handle_c.cancel_goal_async()
        while not cancel_fut.done():
            time.sleep(0.02)
        res_c_fut = handle_c.get_result_async()
        while not res_c_fut.done():
            time.sleep(0.02)
        wrapped_c = res_c_fut.result()
        assert wrapped_c.status == GoalStatus.STATUS_CANCELED
        assert wrapped_c.result.leader_stopped and wrapped_c.result.follower_stopped

        print('ROS2_DDS_BRIDGE_CHECKS_PASS')
    finally:
        ex.shutdown()
        for n in (harness, coop_node, detect_node):
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
