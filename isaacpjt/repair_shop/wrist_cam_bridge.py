"""수요 구동(On-Demand) 손목 D455 카메라 & TF ROS 2 스냅샷 발행기 (PC A · run_sim.py 전용).

detect_server 가 Detect 요청을 처리하는 동안에만 /<ns>/wrist_cam/observe (Bool) 를 반복해서 보낸다.
그 신호가 살아 있고 팔이 비어 있을 때만:
  1. 0.80m 공구함 테이블 상판을 내려다보는 안전 관측 관절각(_OBSERVE_Q)으로 이동
  2. Replicator 렌더 프로덕트에서 RGB(rgb8) + Depth(32FC1, m) 캡처
  3. CameraInfo 및 /<ns>/tf (base_link -> d455_camera_optical_frame) 와 함께 동기 발행
신호가 없으면(대기 · 주행) 구독자가 있어도 팔을 움직이지 않고 렌더링·직렬화도 하지 않는다.
"""
import math
import time

import numpy as np

from arm_link import q_inv, q_mul, q_rot, robot_base_path, world_pose

# +0.25m 전방 장착 + +0.25m UR 받침대 기준 0.80m 작업대 위 고공 안전 관측 경유/목표 자세
#   _OBSERVE_VIA_Q: tool0=(+0.47, +0.26, 1.47m) / tip_z=1.25m (상판 모서리 밖·상판 45cm 위 안전 통과)
#   _OBSERVE_Q:     tool0=(+0.88, +0.39, 1.48m) / tip_z=1.26m (상판 위 46cm 고도에서 수직 하향 촬영 · 충돌 0)
_OBSERVE_VIA_Q = np.deg2rad([18.0, -100.0, 75.0, 115.0, 90.0, -24.0])
_OBSERVE_Q = np.deg2rad([18.0, -82.0, 56.0, -64.0, -90.0, 18.0])
OBSERVE_TTL = 2.0      # 마지막 요청 신호 뒤 이만큼(wall s) 지나면 관측 종료 · 팔 접기


class WristCamBridge:
    def __init__(self, ros_node, robot_cfg: dict, cfg: dict):
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import Bool, String
        from tf2_msgs.msg import TFMessage

        self._Image = Image
        self._CameraInfo = CameraInfo
        self._TransformStamped = TransformStamped
        self._TFMessage = TFMessage

        self.node = ros_node
        self.rcfg = robot_cfg
        self.ns = robot_cfg['name']
        self.rprim = robot_cfg['prim']
        self.cam_prim = (
            f'{self.rprim}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
        )
        self.optical_frame = 'd455_camera_optical_frame'

        cam_cfg = cfg.get('camera') or {}
        self.width = int(cam_cfg.get('width', 640))
        self.period = 1.0 / max(1.0, float(cam_cfg.get('rate_hz', 5.0)))
        self._next_pub = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.pub_rgb = ros_node.create_publisher(Image, f'/{self.ns}/wrist_cam/rgb', qos)
        self.pub_depth = ros_node.create_publisher(Image, f'/{self.ns}/wrist_cam/depth', qos)
        self.pub_info = ros_node.create_publisher(CameraInfo, f'/{self.ns}/wrist_cam/camera_info', qos)
        self.pub_tf = ros_node.create_publisher(TFMessage, f'/{self.ns}/tf', 10)

        self.scan_rgb = ros_node.create_publisher(Image, f'/{self.ns}/wrist_cam/toolbox_rgb', qos)
        self.scan_depth = ros_node.create_publisher(Image, f'/{self.ns}/wrist_cam/toolbox_depth', qos)
        self.scan_info = ros_node.create_publisher(CameraInfo, f'/{self.ns}/wrist_cam/toolbox_info', qos)

        self._rp = None
        self._ann_rgb = None
        self._ann_depth = None
        self._height = 403
        self._fx = self._fy = 385.0
        self._cx = self.width / 2.0
        self._cy = self._height / 2.0
        self._observing = False
        self._obs_via_done = False
        self._observe_until = 0.0
        ros_node.create_subscription(Bool, f'/{self.ns}/wrist_cam/observe', self._on_observe, 1)
        self.scan_id = None
        self._scan_goal = None
        self._scan_settled = None
        self._scan_returning = False
        self._last_scan = None
        self._scan_reply = ros_node.create_publisher(String, f'/{self.ns}/wrist_cam/toolbox_status', 10)
        self._String = String
        ros_node.create_subscription(String, f'/{self.ns}/wrist_cam/toolbox_observe', self._on_toolbox, 10)

    def _on_toolbox(self, msg):
        parts = msg.data.split()
        if len(parts) != 2:
            return
        token, mode = parts
        if token == self.scan_id:
            if not self._scan_returning:
                self._observe_until = time.monotonic() + OBSERVE_TTL if mode == 'scan' else 0.0
        elif mode == 'scan' and self.scan_id is None and token != self._last_scan:
            self.scan_id = token
            self._observe_until = time.monotonic() + OBSERVE_TTL
            self._scan_goal = self._scan_settled = None
            self._observing = False
            print(f'[toolbox] TOOLBOX_SCAN_START {self.ns}', flush=True)

    def scan_home_result(self, result):
        if self._scan_returning:
            self._scan_reply.publish(self._String(data=f'{self.scan_id} {result}'))
            print(f'[toolbox] SCAN_HOME {self.ns} {result}', flush=True)
            self._last_scan, self.scan_id = self.scan_id, None
            self._scan_returning = False
            self._observing = self._obs_via_done = False

    def _toolbox_ready(self, arm, sim_time):
        from toolbox_grasp.front_scan import FRONT_HOME, front_scan_joints

        if self._scan_returning or arm.homing:
            return False
        if time.monotonic() >= self._observe_until:
            self._scan_returning = True
            arm._start_home()
            return False
        if not arm.motion._ready():
            return False
        if self._scan_goal is None:
            status = arm.motion.goto_joints(FRONT_HOME)
            if status == 'running':
                return False
            try:
                if status != 'done':
                    raise ValueError('front_home_failed')
                self._scan_goal = front_scan_joints(arm.motion, self.rcfg, self.cam_prim)
                print(f'[toolbox] SCAN_TARGET {self.ns} {np.rad2deg(self._scan_goal)}', flush=True)
            except Exception as exc:
                print(f'[toolbox] SCAN_FAILED {self.ns} {exc}', flush=True)
                self._scan_returning = True
                arm._start_home()
                return False
        status = arm.motion.goto_joints(self._scan_goal)
        if status != 'done':
            self._scan_settled = None
            if status == 'fail':
                self._scan_returning = True
                arm._start_home()
            return False
        if self._scan_settled is None:
            self._scan_settled = sim_time
        if sim_time - self._scan_settled < 0.1:
            return False
        if not self._observing:
            actual = arm.motion._positions(arm.motion.arm)
            print(f'[toolbox] TOOLBOX_SCAN_READY {self.ns} actual={np.rad2deg(actual)}', flush=True)
        self._observing = True
        return True


    def _on_observe(self, msg):
        self._observe_until = time.monotonic() + OBSERVE_TTL if msg.data else 0.0

    def has_subscribers(self) -> bool:
        return (
            self.pub_rgb.get_subscription_count() > 0
            or self.pub_depth.get_subscription_count() > 0
            or self.pub_info.get_subscription_count() > 0
        )

    def _ensure_replicator(self) -> bool:
        if self._rp is not None:
            return True
        import omni.replicator.core as rep
        import omni.usd
        from pxr import UsdGeom

        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(self.cam_prim)
        if not prim or not prim.IsValid():
            return False
        cam = UsdGeom.Camera(prim)
        f_mm = float(cam.GetFocalLengthAttr().Get())
        hap = float(cam.GetHorizontalApertureAttr().Get())
        vap = float(cam.GetVerticalApertureAttr().Get())
        self._height = max(1, int(round(self.width * vap / max(hap, 1e-6))))
        self._fx = self.width * f_mm / max(hap, 1e-6)
        self._fy = self._fx
        self._cx = self.width / 2.0
        self._cy = self._height / 2.0

        self._rp = rep.create.render_product(self.cam_prim, (self.width, self._height))
        self._ann_rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        self._ann_depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        self._ann_rgb.attach(self._rp)
        self._ann_depth.attach(self._rp)
        return True

    def step(self, robot_arm, sim_time_sec: float) -> bool:
        """Detect 요청 중에만 고공 경유 관측 자세로 옮겨 스냅샷을 발행한다."""
        if robot_arm.task is not None or robot_arm.pending is not None or robot_arm.coop_locked:
            # 팔 동작 · 접기(응답 대기) · 협동 중에는 팔을 넘겨주고 관측 상태를 버린다.
            self._observing = self._obs_via_done = False
            return False

        if self.scan_id is not None:
            if not self._toolbox_ready(robot_arm, sim_time_sec):
                return False
        else:
            if time.monotonic() >= self._observe_until:
                if self._observing:                  # 요청이 끝남 → 상판 위를 거쳐 접기
                    if robot_arm.motion._ready() and robot_arm.motion.goto_joints(_OBSERVE_VIA_Q) == 'running':
                        self._publish_tf_only(sim_time_sec)
                        return True
                    self._observing = self._obs_via_done = False
                    robot_arm._start_home()
                return False

            # Replicator 렌더 프로덕트는 팔이 이동하는 동안 미리 워밍업해 스냅샷 지연을 제거한다.
            self._ensure_replicator()
            self._observing = True
            robot_arm.homing = False
            if not robot_arm.motion._ready():
                return True
            if not self._obs_via_done:
                cur_q = robot_arm.motion._positions(robot_arm.motion.arm)
                # 이미 고공 자세(목표와 25° 이내)에 있으면 바로 _OBSERVE_Q 로, 아니면 _OBSERVE_VIA_Q 로 먼저 올려 상판 간섭 회피
                if np.max(np.abs(_OBSERVE_Q - cur_q)) < np.deg2rad(25.0):
                    self._obs_via_done = True
                elif robot_arm.motion.goto_joints(_OBSERVE_VIA_Q) == 'done':
                    self._obs_via_done = True
                else:
                    self._publish_tf_only(sim_time_sec)
                    return True
            if robot_arm.motion.goto_joints(_OBSERVE_Q) == 'running':
                # 관측 자세 도달 직후 흔들림 없는 프레임을 보내기 위해 이동 중엔 대기
                self._publish_tf_only(sim_time_sec)
                return True
        if self.scan_id is None and not self.has_subscribers():
            return True

        now = time.monotonic()
        if now < self._next_pub:
            return self._observing
        self._next_pub = now + self.period

        if not self._ensure_replicator():
            return self._observing

        rgb_raw = self._ann_rgb.get_data()
        depth_raw = self._ann_depth.get_data()
        if rgb_raw is None or depth_raw is None:
            return self._observing
        rgb = np.ascontiguousarray(np.asarray(rgb_raw)[..., :3], dtype=np.uint8)
        depth = np.ascontiguousarray(np.asarray(depth_raw), dtype=np.float32)
        if rgb.ndim != 3 or depth.ndim != 2 or rgb.shape[:2] != depth.shape[:2]:
            return self._observing

        h, w = rgb.shape[:2]
        sec = int(max(0.0, float(sim_time_sec)))
        nsec = int((max(0.0, float(sim_time_sec)) - sec) * 1e9)

        self._publish_tf_only(sim_time_sec)

        rgb_msg = self._Image()
        rgb_msg.header.stamp.sec = sec
        rgb_msg.header.stamp.nanosec = nsec
        rgb_msg.header.frame_id = self.optical_frame
        rgb_msg.height = h
        rgb_msg.width = w
        rgb_msg.encoding = 'rgb8'
        rgb_msg.is_bigendian = 0
        rgb_msg.step = w * 3
        rgb_msg.data = rgb.tobytes()

        depth_msg = self._Image()
        depth_msg.header = rgb_msg.header
        depth_msg.height = h
        depth_msg.width = w
        depth_msg.encoding = '32FC1'
        depth_msg.is_bigendian = 0
        depth_msg.step = w * 4
        depth_msg.data = depth.tobytes()

        info_msg = self._CameraInfo()
        info_msg.header = rgb_msg.header
        info_msg.height = h
        info_msg.width = w
        info_msg.distortion_model = 'plumb_bob'
        info_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info_msg.k = [
            float(self._fx), 0.0, float(self._cx),
            0.0, float(self._fy), float(self._cy),
            0.0, 0.0, 1.0,
        ]
        info_msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info_msg.p = [
            float(self._fx), 0.0, float(self._cx), 0.0,
            0.0, float(self._fy), float(self._cy), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]

        if self.scan_id is not None:
            self.scan_rgb.publish(rgb_msg)
            self.scan_depth.publish(depth_msg)
            self.scan_info.publish(info_msg)
        else:
            self.pub_rgb.publish(rgb_msg)
            self.pub_depth.publish(depth_msg)
            self.pub_info.publish(info_msg)
        return self._observing

    def _publish_tf_only(self, sim_time_sec: float):
        base = world_pose(robot_base_path(self.rcfg))
        opt = world_pose(f'{self.rprim}/{self.optical_frame}')
        if base is None or opt is None:
            return
        qi = q_inv(base[1])
        rel_p = q_rot(qi, opt[0] - base[0])
        rel_q = q_mul(qi, opt[1])  # (w, x, y, z)
        norm = float(np.linalg.norm(rel_q))
        if norm < 1e-9 or not np.all(np.isfinite(rel_p)):
            return
        rel_q = rel_q / norm

        sec = int(max(0.0, float(sim_time_sec)))
        nsec = int((max(0.0, float(sim_time_sec)) - sec) * 1e9)
        tf = self._TransformStamped()
        tf.header.stamp.sec = sec
        tf.header.stamp.nanosec = nsec
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = self.optical_frame
        tf.transform.translation.x = float(rel_p[0])
        tf.transform.translation.y = float(rel_p[1])
        tf.transform.translation.z = float(rel_p[2])
        tf.transform.rotation.w = float(rel_q[0])
        tf.transform.rotation.x = float(rel_q[1])
        tf.transform.rotation.y = float(rel_q[2])
        tf.transform.rotation.z = float(rel_q[3])
        self.pub_tf.publish(self._TFMessage(transforms=[tf]))

    def close(self):
        if self._ann_rgb is not None:
            self._ann_rgb.detach()
        if self._ann_depth is not None:
            self._ann_depth.detach()
        if self._rp is not None:
            self._rp.destroy()
            self._rp = None
