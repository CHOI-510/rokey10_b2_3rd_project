"""Publish aligned wrist RGB-D and observation-time TF without commanding the arm."""
import math
from pathlib import Path
import sys

import numpy as np

from arm_link import q_inv, q_mul, q_rot, world_pose

# Isaac's bundled Python can read the pure-Python topic contract without a ROS workspace.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'repair_common'))
from repair_common import names


class WristCamBridge:
    def __init__(self, ros_node, robot_cfg: dict, cfg: dict):
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_msgs.msg import TFMessage

        self._Image = Image
        self._CameraInfo = CameraInfo
        self._TransformStamped = TransformStamped
        self._TFMessage = TFMessage

        self.node = ros_node
        self.ns = robot_cfg['name']
        self.rprim = robot_cfg['prim']
        self.cam_prim = f'{self.rprim}/d455_mount_link/WristD455/RSD455/Camera_Pseudo_Depth'
        self.optical_frame = names.ISAAC_WRIST_OPTICAL

        cam_cfg = cfg.get('camera') or {}
        self.width = int(cam_cfg.get('width', 640))
        self.period = 1.0 / max(1.0, float(cam_cfg.get('rate_hz', 5.0)))
        self._next_pub = 0.0
        self._last_sim_time = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.pub_rgb = ros_node.create_publisher(Image, names.ns(self.ns, names.ISAAC_WRIST_RGB), qos)
        self.pub_depth = ros_node.create_publisher(Image, names.ns(self.ns, names.ISAAC_WRIST_DEPTH), qos)
        self.pub_info = ros_node.create_publisher(CameraInfo, names.ns(self.ns, names.ISAAC_WRIST_INFO), qos)
        self.pub_tf = ros_node.create_publisher(TFMessage, f'/{self.ns}/tf', 10)

        self._rp = None
        self._ann_rgb = None
        self._ann_depth = None
        self._height = 403
        self._fx = self._fy = 385.0
        self._cx = self.width / 2.0
        self._cy = self._height / 2.0
        from isaacsim.core.utils.stage import get_current_stage

        stage = get_current_stage()
        from pxr import UsdGeom

        if (not UsdGeom.Camera(stage.GetPrimAtPath(self.cam_prim))
                or not stage.GetPrimAtPath(f'{self.rprim}/{self.optical_frame}')):
            raise ValueError(f'{self.ns}: verified wrist camera and optical frame required')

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

    def step(self, sim_time):
        if sim_time < self._last_sim_time:
            self._next_pub = 0.0
        self._last_sim_time = sim_time
        if not self.has_subscribers() or sim_time < self._next_pub:
            return
        self._next_pub = sim_time + self.period
        if self._rp is None:
            self._ensure_replicator()
            return

        rgb_raw = self._ann_rgb.get_data()
        depth_raw = self._ann_depth.get_data()
        if rgb_raw is None or depth_raw is None:
            return
        rgb_array = np.asarray(rgb_raw)
        if rgb_array.ndim != 3 or rgb_array.shape[2] < 3:
            return
        rgb = np.ascontiguousarray(rgb_array[..., :3], dtype=np.uint8)
        depth = np.ascontiguousarray(np.asarray(depth_raw), dtype=np.float32)
        if rgb.ndim != 3 or depth.ndim != 2 or rgb.shape[:2] != depth.shape[:2]:
            return

        h, w = rgb.shape[:2]
        stamp = self.node.get_clock().now().to_msg()
        if not self._publish_tf(stamp):
            return
        rgb_msg = self._Image()
        rgb_msg.header.stamp = stamp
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

        self.pub_rgb.publish(rgb_msg)
        self.pub_depth.publish(depth_msg)
        self.pub_info.publish(info_msg)
        return

    def _publish_tf(self, stamp):
        base = world_pose(f"{self.rprim}/base_link")
        opt = world_pose(f'{self.rprim}/{self.optical_frame}')
        if base is None or opt is None:
            return
        qi = q_inv(base[1])
        rel_p = q_rot(qi, opt[0] - base[0])
        rel_q = q_mul(qi, opt[1])  # (w, x, y, z)
        norm = float(np.linalg.norm(rel_q))
        if not math.isfinite(norm) or norm < 1e-9 or not np.all(np.isfinite(rel_p)):
            return
        rel_q = rel_q / norm

        tf = self._TransformStamped()
        tf.header.stamp = stamp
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
        return True

    def close(self):
        if self._ann_rgb is not None:
            self._ann_rgb.detach()
        if self._ann_depth is not None:
            self._ann_depth.detach()
        if self._rp is not None:
            self._rp.destroy()
            self._rp = None
