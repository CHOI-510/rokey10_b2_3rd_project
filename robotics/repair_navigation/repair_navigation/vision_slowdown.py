"""Supplementary speed reduction from aligned RGB-D detections."""

from collections import deque
import math
import time

from geometry_msgs.msg import Twist
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from repair_common import names
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException
from vision_msgs.msg import Detection2DArray

DISTANCE_M = 1.5
SPEED_RATIO = 0.5
FOOTPRINT_HALF_SIZE = np.array([0.52, 0.42])
MAX_AGE_SEC = 1.0
SYNC_TOLERANCE_NS = 50_000_000
RECOVERY_PER_SEC = 0.7


def stamp(message):
    value = message.header.stamp
    return value.sec * 1_000_000_000 + value.nanosec


def object_points(detections, depth, info, transform):
    """Sample central depth pixels and project them into the robot base frame."""
    dtype = {"32FC1": "f4", "16UC1": "u2"}.get(depth.encoding)
    if not dtype or (depth.width, depth.height) != (info.width, info.height):
        raise ValueError("Expected aligned depth and intrinsics")
    dtype = np.dtype(dtype).newbyteorder(">" if depth.is_bigendian else "<")
    pixels = np.ndarray((depth.height, depth.width), dtype=dtype, buffer=bytes(depth.data),
                        strides=(depth.step, dtype.itemsize))
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(map(math.isfinite, (fx, fy, cx, cy))) or min(fx, fy) <= 0:
        raise ValueError("Invalid optical intrinsics")
    t, q = transform.translation, transform.rotation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    points = []
    for detection in detections.detections:
        if not any(result.hypothesis.class_id in {"0", "2"} for result in detection.results):
            continue
        box = detection.bbox
        center = box.center.position
        if not all(map(math.isfinite, (center.x, center.y, box.size_x, box.size_y))) or min(box.size_x, box.size_y) <= 0:
            raise ValueError("Invalid detection bounds")
        xs = np.unique(np.clip(np.rint(np.linspace(center.x - box.size_x / 4, center.x + box.size_x / 4, 9)),
                               0, depth.width - 1).astype(int))
        ys = np.unique(np.clip(np.rint(np.linspace(center.y - box.size_y / 4, center.y + box.size_y / 4, 9)),
                               0, depth.height - 1).astype(int))
        u, v = np.meshgrid(xs, ys)
        z = pixels[v, u].astype(float) * (0.001 if depth.encoding == "16UC1" else 1.0)
        valid = np.isfinite(z) & (z > 0.12) & (z < 8.0)
        if valid.sum() < 5:
            raise ValueError("Insufficient aligned depth for detected object")
        # Exclude distant background while requiring a cluster of near samples.
        near = valid & (z <= np.quantile(z[valid], 0.25) + 0.25)
        optical = np.column_stack(((u[near] - cx) * z[near] / fx,
                                   (v[near] - cy) * z[near] / fy, z[near]))
        base = rotation.apply(optical) + [t.x, t.y, t.z]
        points.extend(base[:, :2])
    return np.asarray(points).reshape(-1, 2)


def body_distance(points):
    """Return the nearest currently observed point outside the base footprint."""
    if not len(points):
        return math.inf
    offsets = np.maximum(abs(points) - FOOTPRINT_HALF_SIZE, 0)
    return float(np.linalg.norm(offsets, axis=1).min())


class VisionSlowdown:
    def __init__(self, node, buffer):
        self.node, self.buffer = node, buffer
        self.distance = node.declare_parameter("vision_slowdown_distance_m", DISTANCE_M).value
        self.ratio = node.declare_parameter("vision_slowdown_ratio", SPEED_RATIO).value
        if not math.isfinite(self.distance) or self.distance <= 0 or not 0 < self.ratio <= 1:
            raise ValueError("Invalid vision slowdown configuration")
        self.depth = deque(maxlen=12)
        self.info = None
        self.pending = None
        self.sample = None
        self.last_detection_stamp = 0
        self.scale = 1.0
        self.last_apply = time.monotonic()
        node.create_subscription(Image, names.NAV_CAM_DEPTH, self.on_depth, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, names.NAV_CAM_INFO, self.on_info, qos_profile_sensor_data)
        node.create_subscription(Detection2DArray, names.NAV_CAM_DETECTIONS, self.on_detections, 1)

    def on_info(self, message):
        self.info = message
        self.match()

    def on_depth(self, message):
        if self.depth and stamp(message) < stamp(self.depth[-1]):
            self.depth.clear()
            self.pending = self.sample = None
            self.last_detection_stamp = 0
        self.depth.append(message)
        self.match()

    def on_detections(self, message):
        ns = stamp(message)
        if ns <= self.last_detection_stamp:
            return
        self.last_detection_stamp = ns
        self.sample = None
        self.pending = message if message.detections else None
        self.match()

    def match(self):
        if self.pending is None or not self.depth or self.info is None:
            return
        detection = self.pending
        ns = stamp(detection)
        now_ns = self.node.get_clock().now().nanoseconds
        if not 0 <= now_ns - ns <= MAX_AGE_SEC * 1e9:
            return
        depth = min(self.depth, key=lambda image: abs(stamp(image) - ns))
        if abs(stamp(depth) - ns) > SYNC_TOLERANCE_NS:
            return
        self.pending = None
        if not (detection.header.frame_id == depth.header.frame_id == self.info.header.frame_id):
            return
        try:
            pose = self.buffer.lookup_transform("base_link", depth.header.frame_id, Time()).transform
            points = object_points(detection, depth, self.info, pose)
        except (TransformException, ValueError):
            return
        self.sample = (ns, time.monotonic(), points)

    def apply(self, command):
        now = time.monotonic()
        dt = min(0.1, now - self.last_apply)
        self.last_apply = now
        fresh = self.sample is not None and now - self.sample[1] <= MAX_AGE_SEC
        if fresh:
            ns, _, points = self.sample
            age = self.node.get_clock().now().nanoseconds - ns
            fresh = 0 <= age <= MAX_AGE_SEC * 1e9
        if not fresh:
            self.sample = None
        distance = body_distance(points) if fresh else math.inf
        if command == Twist():
            return command
        if distance <= self.distance:
            if self.scale == 1.0:
                self.node.get_logger().info(f"Vision slowdown: distance={distance:.3f} m")
            self.scale = self.ratio
        elif self.scale < 1.0:
            self.scale = min(1.0, self.scale + dt * RECOVERY_PER_SEC)
            if self.scale == 1.0:
                self.node.get_logger().info("Vision slowdown: full speed available")
        if self.scale == 1.0:
            return command
        result = Twist()
        for field in ("linear", "angular"):
            for axis in ("x", "y", "z"):
                setattr(getattr(result, field), axis, self.scale * getattr(getattr(command, field), axis))
        return result
