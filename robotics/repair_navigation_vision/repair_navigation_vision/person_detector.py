"""Detect people in the latest ROS camera image using local YOLO11n weights."""

import math
import os
from pathlib import Path
from threading import Lock
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from repair_common import names
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class ModelUnavailable(RuntimeError):
    """Local inference dependencies or weights could not be loaded."""


def load_model(model_path):
    path = Path(model_path).expanduser()
    if not path.is_file():
        raise ModelUnavailable(f"Local YOLO11n weights not found: {path}. Set model_path to an available .pt checkpoint")
    if path.suffix.lower() != ".pt":
        raise ModelUnavailable(f"Expected local YOLO11n .pt weights: {path}")

    os.environ["YOLO_AUTOINSTALL"] = "false"
    try:
        from ultralytics import YOLO

        return YOLO(str(path.resolve()), task="detect")
    except Exception as exc:
        raise ModelUnavailable(f"Could not load YOLO weights {path}: {exc}") from exc


class PersonDetector(Node):
    node_name = "person_detector"
    default_model_path = "yolo11n.pt"
    rgb_topic = "front_cam/rgb"
    detections_topic = "front_cam/person_detections"
    debug_topic = "front_cam/debug_image"
    classes = {0: ("person", (0, 255, 0))}
    reliable_debug = False

    def __init__(self):
        super().__init__(self.node_name)
        self.declare_parameter("model_path", self.default_model_path)
        self.declare_parameter("robot_namespace", "robot1")
        self.declare_parameter("confidence", 0.5)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("cpu_threads", 0)
        self.declare_parameter("image_size", 640)
        self.declare_parameter("max_rate_hz", 5.0)
        self.declare_parameter("image_timeout_sec", 2.0)
        self.declare_parameter("max_image_age_sec", 1.0)

        self.confidence = self.get_parameter("confidence").value
        self.device = self.get_parameter("device").value
        cpu_threads = self.get_parameter("cpu_threads").value
        self.image_size = self.get_parameter("image_size").value
        rate = self.get_parameter("max_rate_hz").value
        self.timeout = self.get_parameter("image_timeout_sec").value
        self.max_age = self.get_parameter("max_image_age_sec").value
        if not 0.0 < self.confidence <= 1.0:
            raise ValueError("confidence must be in (0, 1]")
        if not 0.0 < rate <= 30.0:
            raise ValueError("max_rate_hz must be in (0, 30]")
        if cpu_threads < 0 or self.image_size < 32 or self.image_size % 32:
            raise ValueError("Expected nonnegative CPU threads and image size divisible by 32")
        if not all(math.isfinite(v) and v > 0 for v in (self.timeout, self.max_age)):
            raise ValueError("image_timeout_sec and max_image_age_sec must be finite and positive")

        namespace = self.get_parameter("robot_namespace").value.strip("/")
        def topic(suffix):
            return names.ns(namespace, suffix) if namespace else f'/{suffix}'

        rgb_topic = self.declare_parameter("rgb_topic", topic(self.rgb_topic)).value
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        camera_reliable = self.declare_parameter(
            "camera_reliable",
            bool(self.get_parameter("use_sim_time").value)
        ).value

        camera_qos = QoSProfile(
            depth=1,
            reliability=(
                ReliabilityPolicy.RELIABLE
                if camera_reliable
                else ReliabilityPolicy.BEST_EFFORT
            )
        )

        self.detections = self.create_publisher(Detection2DArray, topic(self.detections_topic), 1)
        self.debug = self.create_publisher(Image, topic(self.debug_topic), 1 if self.reliable_debug else image_qos)
        self.bridge = CvBridge()

        self._lock = Lock()
        self._latest = None
        self._last_rx = None
        self._status = None
        self._last_start = float("-inf")
        self._period = 1.0 / rate
        self._started = time.monotonic()
        if self.device == "cpu" and cpu_threads:
            import torch

            torch.set_num_threads(cpu_threads)
        self._model = load_model(self.get_parameter("model_path").value)

        # Separate callback groups keep replacing the pending frame during inference.
        self._image_group = MutuallyExclusiveCallbackGroup()
        self._inference_group = MutuallyExclusiveCallbackGroup()
        self._subscription = self.create_subscription(
            Image, rgb_topic, self._receive, camera_qos, callback_group=self._image_group
        )
        # Poll faster than the rate limit so timer jitter does not skip a full interval.
        self._timer = self.create_timer(
            min(0.01, self._period / 4),
            self._process_latest,
            callback_group=self._inference_group,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self._report("waiting", "Waiting for the first camera image")

    def _receive(self, image):
        with self._lock:
            received = time.monotonic()
            self._latest = image, received
            self._last_rx = received

    def _report(self, state, message, *, warning=False):
        if state == self._status:
            return
        self._status = state
        logger = self.get_logger()
        (logger.warning if warning else logger.info)(message)

    def _is_delayed(self, image, received):
        if time.monotonic() - received > self.max_age:
            return True
        stamp = image.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        now_ns = self.get_clock().now().nanoseconds
        # A zero stamp or a /clock that has not started has no usable source age.
        return (
            stamp_ns != 0
            and now_ns != 0
            and abs(now_ns - stamp_ns) > self.max_age * 1_000_000_000
        )

    def _process_latest(self):
        with self._lock:
            now = time.monotonic()
            last_rx = self._last_rx
            if now - self._last_start < self._period:
                return
            pending = self._latest
            self._latest = None

        if last_rx is None:
            if now - self._started >= self.timeout:
                self._report("no_image", "No camera image received", warning=True)
            return
        if now - last_rx >= self.timeout:
            self._report("disconnected", "Camera input timed out", warning=True)
            return
        if pending is None:
            return

        image, received = pending
        if self._is_delayed(image, received):
            self._report("delayed", "Camera image is stale or its clock is out of sync", warning=True)
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
            self._last_start = time.monotonic()
            result = self._model.predict(
                bgr, classes=list(self.classes), conf=self.confidence, device=self.device,
                imgsz=self.image_size, verbose=False,
            )[0]
            if self._is_delayed(image, received):
                self._report("delayed", "Inference result exceeded the image age limit", warning=True)
                return
            self._publish(image, bgr, result)
        except Exception as exc:
            self._report("processing_error", f"Camera conversion or inference failed: {exc}", warning=True)

    def _publish(self, image, bgr, result):
        output = Detection2DArray()
        output.header = image.header
        annotated = bgr.copy() if self.debug.get_subscription_count() else None
        height, width = bgr.shape[:2]
        boxes = result.boxes

        if boxes is not None:
            for coordinates, score, class_id in zip(
                boxes.xyxy.cpu().tolist(), boxes.conf.cpu().tolist(), boxes.cls.cpu().tolist()
            ):
                if class_id not in self.classes:
                    continue
                name, color = self.classes[int(class_id)]
                x1, y1, x2, y2 = coordinates
                if not all(math.isfinite(v) for v in (*coordinates, score)):
                    continue
                x1, x2 = max(0.0, x1), min(float(width), x2)
                y1, y2 = max(0.0, y1), min(float(height), y2)
                if x2 <= x1 or y2 <= y1:
                    continue
                detection = Detection2D()
                detection.header = image.header
                detection.bbox.center.position.x = (x1 + x2) / 2
                detection.bbox.center.position.y = (y1 + y2) / 2
                detection.bbox.size_x = x2 - x1
                detection.bbox.size_y = y2 - y1
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = str(int(class_id))
                hypothesis.hypothesis.score = score
                detection.results.append(hypothesis)
                output.detections.append(detection)

                if annotated is None:
                    continue
                corner = int(x1), int(y1)
                opposite = min(width - 1, int(x2)), min(height - 1, int(y2))
                cv2.rectangle(annotated, corner, opposite, color, 2)
                cv2.putText(
                    annotated, f"{name} {score:.2f}", (corner[0], max(14, corner[1] - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA,
                )

        self.detections.publish(output)
        if annotated is not None:
            self.debug.publish(self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8", header=image.header))
        if output.detections:
            self._report("detected", "Requested object class detected")
        else:
            self._report("no_person", "Camera image processed without a requested object detection")


def main(args=None, *, detector=PersonDetector):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = detector()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except (ModelUnavailable, ValueError) as exc:
        get_logger(detector.node_name).error(str(exc))
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
