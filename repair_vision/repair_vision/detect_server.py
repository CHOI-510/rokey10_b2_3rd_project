"""Identify a requested class in a synchronized, robot-specific RGB-D observation."""
from collections import OrderedDict
import math
from pathlib import Path
from threading import Condition
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from repair_interfaces.srv import Detect
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

from repair_common import names

def decode_rgb_image(msg: Image) -> np.ndarray:
    """sensor_msgs/Image → HxWx3 uint8 RGB (행 패딩 msg.step 및 rgb8/bgr8/rgba8/bgra8 처리)."""
    h, w = int(msg.height), int(msg.width)
    enc = (msg.encoding or 'rgb8').lower()
    if h <= 0 or w <= 0:
        raise ValueError(f'유효하지 않은 이미지 크기: {w}x{h}')
    if enc in ('rgb8', 'bgr8'):
        ch = 3
    elif enc in ('rgba8', 'bgra8'):
        ch = 4
    else:
        raise ValueError(f'지원하지 않는 RGB 인코딩: {msg.encoding}')
    step = int(msg.step) if int(msg.step) >= w * ch else w * ch
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if buf.size < h * step:
        raise ValueError(f'RGB 버퍼 크기 부족: {buf.size} < {h * step}')
    arr = buf[: h * step].reshape(h, step)[:, : w * ch].reshape(h, w, ch)
    if enc == 'rgb8':
        return np.ascontiguousarray(arr)
    if enc == 'bgr8':
        return np.ascontiguousarray(arr[..., ::-1])
    if enc == 'rgba8':
        return np.ascontiguousarray(arr[..., :3])
    return np.ascontiguousarray(arr[..., 2::-1])


def decode_depth_image(msg: Image) -> np.ndarray:
    """sensor_msgs/Image → HxW float32 (단위: m, 32FC1 및 16UC1 mm 지원)."""
    h, w = int(msg.height), int(msg.width)
    enc = (msg.encoding or '32fc1').lower()
    if h <= 0 or w <= 0:
        raise ValueError(f'유효하지 않은 depth 크기: {w}x{h}')
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('32fc1', 'float32'):
        row_bytes = int(msg.step) if int(msg.step) >= w * 4 else w * 4
        if buf.size < h * row_bytes:
            raise ValueError(f'Depth(32FC1) 버퍼 크기 부족: {buf.size} < {h * row_bytes}')
        raw = buf[: h * row_bytes].reshape(h, row_bytes)[:, : w * 4]
        return np.frombuffer(np.ascontiguousarray(raw).tobytes(), dtype='>f4' if msg.is_bigendian else '<f4').reshape(h, w)
    if enc in ('16uc1', 'mono16'):
        row_bytes = int(msg.step) if int(msg.step) >= w * 2 else w * 2
        if buf.size < h * row_bytes:
            raise ValueError(f'Depth(16UC1) 버퍼 크기 부족: {buf.size} < {h * row_bytes}')
        raw = buf[: h * row_bytes].reshape(h, row_bytes)[:, : w * 2]
        mm = np.frombuffer(np.ascontiguousarray(raw).tobytes(), dtype='>u2' if msg.is_bigendian else '<u2').reshape(h, w)
        return mm.astype(np.float32) * 0.001
    raise ValueError(f'지원하지 않는 depth 인코딩: {msg.encoding}')


def stamp_ns(message):
    return Time.from_msg(message.header.stamp).nanoseconds


class Snapshot:
    """Collect bounded sets of messages with exactly matching observation stamps."""

    def __init__(self, node, robot, group):
        self._data = OrderedDict()
        self._condition = Condition()
        self._subscriptions = []
        for key, message, topic in (
            ('rgb', Image, names.ISAAC_WRIST_RGB),
            ('depth', Image, names.ISAAC_WRIST_DEPTH),
            ('info', CameraInfo, names.ISAAC_WRIST_INFO),
            ('tf', TFMessage, 'tf'),
        ):
            self._subscriptions.append(node.create_subscription(
                message, names.ns(robot, topic), self._receiver(key),
                qos_profile_sensor_data, callback_group=group,
            ))

    def _receiver(self, key):
        def receive(message):
            samples = message.transforms if key == 'tf' else [message]
            with self._condition:
                for sample in samples:
                    if key == 'tf' and (sample.header.frame_id != 'base_link'
                                        or sample.child_frame_id != names.ISAAC_WRIST_OPTICAL):
                        continue
                    stamp = stamp_ns(sample)
                    if stamp > 0:
                        self._data.setdefault(stamp, {})[key] = sample
                while len(self._data) > 8:
                    self._data.popitem(last=False)
                self._condition.notify_all()
        return receive

    def wait(self, minimum, timeout):
        deadline = monotonic() + timeout
        with self._condition:
            while True:
                complete = [stamp for stamp, data in self._data.items()
                            if stamp >= minimum and len(data) == 4]
                if complete:
                    return self._data[max(complete)].copy()
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise TimeoutError('synchronized wrist RGB-D and TF snapshot missing')
                self._condition.wait(remaining)

    def close(self, node):
        for subscription in self._subscriptions:
            node.destroy_subscription(subscription)


def estimate_pose(frame, robot, mask):
    info = frame['info']
    depth = decode_depth_image(frame['depth'])
    if mask.shape != depth.shape or depth.shape != (info.height, info.width):
        raise ValueError('mask, depth and camera calibration dimensions differ')
    ys, xs = np.nonzero(mask)
    z = depth[ys, xs]
    valid = np.isfinite(z) & (z > 0.05) & (z < 5.0)
    if np.count_nonzero(valid) < 12:
        raise ValueError('insufficient classified pixels with valid depth')
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0:
        raise ValueError('invalid camera intrinsics')
    z = z[valid]
    points = np.column_stack(((xs[valid] - cx) * z / fx, (ys[valid] - cy) * z / fy, z))
    tf = frame['tf'].transform
    q = np.array([tf.rotation.x, tf.rotation.y, tf.rotation.z])
    w = tf.rotation.w
    translation = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
    if not np.isfinite(translation).all() or not np.isclose(
        np.linalg.norm([*q, w]), 1.0, atol=1e-3,
    ):
        raise ValueError('invalid base_link transform')
    cross = 2 * np.cross(q, points)
    points = points + w * cross + np.cross(q, cross) + translation
    xy = points[:, :2] - points[:, :2].mean(axis=0)
    _, axes = np.linalg.eigh(xy.T @ xy)
    axis = axes[:, -1]
    yaw = math.atan2(axis[1], axis[0]) % math.pi
    pose = PoseStamped()
    pose.header.stamp = info.header.stamp
    pose.header.frame_id = names.base_frame(robot)
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, np.median(points, axis=0))
    pose.pose.orientation.w = math.cos(yaw / 2)
    pose.pose.orientation.z = math.sin(yaw / 2)
    return pose


class DetectServer(Node):
    def __init__(self, predictor=None):
        super().__init__('detect_server')
        self.declare_parameter('robots', ['robot1', 'robot2', 'robot3', 'robot4'])
        self.declare_parameter('weights', '')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('item_classes', [
            'driver=drill', 'wrench=spanner', 'front_bumper=front_bumper',
            *[f'{item}={item}' for item in (
                names.TOOL_SET_A, names.TOOL_SET_B, names.BULB_BOX,
                names.ENGINE_OIL, names.WASHER_FLUID,
            )],
        ])
        self.declare_parameter('snapshot_timeout_s', 4.0)
        self.declare_parameter('max_observation_age_s', 2.0)
        self._predictor = predictor
        self._sensor_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Detect, names.DETECT, self._on_detect)

    def _predict(self, rgb, label):
        if self._predictor is None:
            from repair_vision.segmentation import Segmenter

            weights = Path(self.get_parameter('weights').value).expanduser()
            if not weights.is_file():
                raise ValueError('configure weights with a local instance segmentation model')
            self._predictor = Segmenter(weights, self.get_parameter('device').value)
        return self._predictor(rgb, label)

    def _on_detect(self, req, res):
        robot = req.robot_id
        classes = dict(entry.split('=', 1) for entry in self.get_parameter('item_classes').value)
        label = classes.get(req.item)
        if (robot not in self.get_parameter('robots').value or not label
                or list(classes.values()).count(label) != 1):
            return res
        try:
            minimum = self.get_clock().now().nanoseconds
            snapshot = Snapshot(self, robot, self._sensor_group)
            try:
                frame = snapshot.wait(minimum, self.get_parameter('snapshot_timeout_s').value)
            finally:
                snapshot.close(self)
            if any(frame[key].header.frame_id != names.ISAAC_WRIST_OPTICAL
                   for key in ('rgb', 'depth', 'info')):
                raise ValueError('inconsistent optical frames')
            rgb = decode_rgb_image(frame['rgb'])
            if rgb.shape[:2] != (frame['info'].height, frame['info'].width):
                raise ValueError('RGB and calibration dimensions differ')
            mask = self._predict(rgb, label)
            pose = estimate_pose(frame, robot, mask)
            age = (self.get_clock().now().nanoseconds - stamp_ns(pose)) / 1e9
            if not 0 <= age <= self.get_parameter('max_observation_age_s').value:
                raise ValueError(f'observation age out of range: {age:.3f} s')
            res.pose = pose
            res.success = True
        except Exception as exc:
            self.get_logger().warning(f'{robot} {req.item}: Detect failed: {exc}')
        return res


def main():
    rclpy.init()
    node = DetectServer()
    ex = MultiThreadedExecutor(num_threads=2)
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
