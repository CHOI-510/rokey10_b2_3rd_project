"""Publish wrist RGB-D and TF when the arm observation controller permits capture."""
import math
import time

import numpy as np

from arm_link import q_inv, q_mul, q_rot, robot_base_path, world_pose

from shop_config import load_common

_OBSERVATION = load_common('manipulation/observation_profiles.yaml')
OBSERVE_TTL = _OBSERVATION['request_ttl_wall_s']


class WristCamBridge:
    def __init__(self, ros_node, robot_cfg: dict, cfg: dict, *, local_only=False):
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
        wrist = _OBSERVATION['wrist']
        self.cam_prim = f'{self.rprim}/{wrist["prim_suffix"]}'
        self.optical_frame = wrist['optical_frame']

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
        self._rp_enabled = False
        self._ann_rgb = None
        self._ann_depth = None
        self._height = 403
        self._fx = self._fy = 385.0
        self._cx = self.width / 2.0
        self._cy = self._height / 2.0
        self.observe_until = 0.0
        self.scan_until = 0.0
        if not local_only:
            ros_node.create_subscription(Bool, f'/{self.ns}/wrist_cam/observe', self._on_observe, 1)
        self.scan_id = None
        self._logged_scan = None
        self.scan_front = False
        self.scan_oblique = False
        self.scan_retail = False
        self.stock_item = None
        self.stock_front = False
        self.local_token = None
        self.last_scan_result = None
        self.last_scan_captured = False
        self._scan_returning = False
        self._last_scan = None
        self._scan_reply = ros_node.create_publisher(String, f'/{self.ns}/wrist_cam/toolbox_status', 10)
        self._String = String
        if not local_only:
            ros_node.create_subscription(String, f'/{self.ns}/wrist_cam/toolbox_observe', self._on_toolbox, 10)

    def _on_toolbox(self, msg):
        fields = msg.data.split()
        if len(fields) != 2:
            return
        token, mode = fields
        stock_mode, _, stock_item = mode.partition(':')
        stock = stock_mode in ('stock', 'stock_front') and stock_item in ('stock_box_s', 'stock_box_l')
        observe = mode in ('scan', 'top', 'oblique', 'retail') or stock
        if token == self.scan_id and not self._scan_returning:
            self.scan_until = time.monotonic() + OBSERVE_TTL if observe else 0.0
        elif observe and self.scan_id is None and token != self._last_scan:
            self.scan_id = token
            self.scan_front = mode == 'scan'
            self.scan_oblique = mode == 'oblique'
            self.scan_retail = mode == 'retail'
            self.stock_item = stock_item if stock else None
            self.stock_front = stock and stock_mode == 'stock_front'
            self.scan_until = time.monotonic() + OBSERVE_TTL

    def request_local_scan(self, token):
        self.local_token = self.scan_id = token
        self.scan_front = True
        self.scan_oblique = False
        self.scan_retail = False
        self.stock_item = None
        self.stock_front = False
        self.last_scan_result = None
        self.last_scan_captured = False
        self.scan_until = time.monotonic() + 30.0

    def complete_after_home(self, *, failed):
        self._scan_returning = True
        self._scan_failed = failed

    def scan_home_result(self, result):
        if self._scan_returning:
            status = 'failed' if self._scan_failed else result
            if self.scan_id == self.local_token:
                self.last_scan_result = status
                self.local_token = None
            else:
                self._scan_reply.publish(self._String(data=f'{self.scan_id} {status}'))
            self._last_scan, self.scan_id = self.scan_id, None
            self._scan_returning = False

    def _on_observe(self, msg):
        self.observe_until = time.monotonic() + OBSERVE_TTL if msg.data else 0.0

    def has_subscribers(self) -> bool:
        return (
            self.pub_rgb.get_subscription_count() > 0
            or self.pub_depth.get_subscription_count() > 0
            or self.pub_info.get_subscription_count() > 0
        )

    def set_render_enabled(self, enabled: bool):
        if self._rp is None or self._rp_enabled == bool(enabled):
            return
        try:
            self._rp.hydra_texture.set_updates_enabled(bool(enabled))
            self._rp_enabled = bool(enabled)
        except Exception:
            pass

    def sync_idle_power(self, arm_busy: bool):
        if self._rp is None:
            return
        now = time.monotonic()
        needed = (
            bool(arm_busy)
            or self.scan_id is not None
            or now < self.scan_until
            or now < self.observe_until
            or self.has_subscribers()
        )
        self.set_render_enabled(needed)

    def prepare_capture(self) -> bool:
        if self._rp is not None:
            self.set_render_enabled(True)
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
        self._rp_enabled = True
        self._ann_rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        self._ann_depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        self._ann_rgb.attach(self._rp)
        self._ann_depth.attach(self._rp)
        return True

    def read_rgbd(self):
        """Read the latest rendered RGB-D frame and intrinsics without publishing."""
        if not self.prepare_capture():
            return

        rgb_raw = self._ann_rgb.get_data()
        depth_raw = self._ann_depth.get_data()
        if rgb_raw is None or depth_raw is None:
            return
        rgb_raw = np.asarray(rgb_raw)
        if rgb_raw.ndim != 3 or rgb_raw.shape[2] < 3:
            return None
        rgb = np.ascontiguousarray(rgb_raw[..., :3], dtype=np.uint8)
        depth = np.ascontiguousarray(np.asarray(depth_raw), dtype=np.float32)
        if rgb.ndim != 3 or depth.ndim != 2 or rgb.shape[:2] != depth.shape[:2]:
            return
        return rgb, depth, self._fx, self._fy

    def publish_capture(self, sim_time_sec: float, *, front: bool):
        if not front and not self.has_subscribers():
            return

        now = time.monotonic()
        if now < self._next_pub:
            return
        self._next_pub = now + self.period

        frame = self.read_rgbd()
        if frame is None:
            return
        rgb, depth, _, _ = frame

        h, w = rgb.shape[:2]
        sec = int(max(0.0, float(sim_time_sec)))
        nsec = int((max(0.0, float(sim_time_sec)) - sec) * 1e9)

        if front and self._logged_scan != self.scan_id:
            base = world_pose(robot_base_path(self.rcfg))
            camera = world_pose(self.cam_prim)
            authored = world_pose(f'{self.rprim}/{self.optical_frame}')
            if base is not None and camera is not None and authored is not None:
                optical_q = q_mul(camera[1], (0.0, 1.0, 0.0, 0.0))
                print(f'[{self.ns}] wrist scan sim_s={sim_time_sec:.6f} '
                      f'base_world_m={base[0].tolist()} base_q={base[1].tolist()} '
                      f'render_world_m={camera[0].tolist()} render_optical_q={optical_q.tolist()} '
                      f'authored_world_m={authored[0].tolist()} authored_q={authored[1].tolist()} '
                      f'fx_px={self._fx:.3f} fy_px={self._fy:.3f}', flush=True)
                self._logged_scan = self.scan_id

        self.publish_tf(sim_time_sec)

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

        if front:
            self.scan_rgb.publish(rgb_msg)
            self.scan_depth.publish(depth_msg)
            self.scan_info.publish(info_msg)
            if self.local_token is not None:
                self.last_scan_captured = True
                self.scan_until = 0.0
        else:
            self.pub_rgb.publish(rgb_msg)
            self.pub_depth.publish(depth_msg)
            self.pub_info.publish(info_msg)
        return

    def publish_tf(self, sim_time_sec: float):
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
