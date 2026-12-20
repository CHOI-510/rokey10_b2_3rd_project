"""실제 비전 서버 (PC C · 지환) → /vision/detect · 로봇 4대 공용 1개.

스냅샷 방식: 요청이 올 때만 해당 로봇 손목 카메라에서 RGB · depth · camera_info 한 세트를 받는다.
  1. /<robot_id>/wrist_cam/{rgb, depth, camera_info} 를 스냅샷 구독으로 1세트 수신 후 즉시 해제
     (받는 동안 /<robot_id>/wrist_cam/observe 를 0.2 s 마다 보내 Isaac 팔을 관측 자세로 둔다)
  2. 요청 품목에 연결된 캐시 모델의 inference_engine.predict(rgb, seg_cls) 로 마스크 추론
  3. 마스크 침식(1px) 영역의 유효 depth 중앙값 + 내부 파라미터(K) → 카메라 광학계 3D 점
  4. /<robot_id>/tf + /<robot_id>/tf_static 로 base_link 기준 변환 → PoseStamped(robotN/base_link) 반환
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from repair_interfaces.srv import Detect
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from uuid import uuid4
from tf2_msgs.msg import TFMessage
import tf2_ros

from repair_common import names
from repair_common.config_loader import ConfigLoader, load_timing, location_xyyaw
from repair_common.stock_approach import offset_xy
from repair_common.retail_geometry import choose_detection, fit_footprint
from repair_common.stock_box_geometry import detect_horizontal_box
from repair_common.toolbox_slots import default_slot
from repair_common.toolbox_slots import slot_specs
from ..core.frame_buffer import CaptureGate
from ..core.model_catalog import ITEM_TO_MODEL, ITEM_TO_SEG13, MODEL_GROUPS, resolve_item_model

DEFAULT_WEIGHTS = os.environ.get(MODEL_GROUPS['seg13']['env'], '')

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)
TF_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=100,
)
TF_STATIC_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=100,
)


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
        return np.frombuffer(np.ascontiguousarray(raw).tobytes(), dtype=np.float32).reshape(h, w)
    if enc in ('16uc1', 'mono16'):
        row_bytes = int(msg.step) if int(msg.step) >= w * 2 else w * 2
        if buf.size < h * row_bytes:
            raise ValueError(f'Depth(16UC1) 버퍼 크기 부족: {buf.size} < {h * row_bytes}')
        raw = buf[: h * row_bytes].reshape(h, row_bytes)[:, : w * 2]
        mm = np.frombuffer(np.ascontiguousarray(raw).tobytes(), dtype=np.uint16).reshape(h, w)
        return mm.astype(np.float32) * 0.001
    raise ValueError(f'지원하지 않는 depth 인코딩: {msg.encoding}')


def erode_mask(mask: np.ndarray, iterations: int = 1) -> np.ndarray:
    """마스크 외곽 배경 깊이 혼입 방지를 위한 1px 이진 침식."""
    out = np.asarray(mask, dtype=bool).copy()
    for _ in range(iterations):
        nxt = out.copy()
        nxt[1:, :] &= out[:-1, :]
        nxt[:-1, :] &= out[1:, :]
        nxt[:, 1:] &= out[:, :-1]
        nxt[:, :-1] &= out[:, 1:]
        if nxt.any():
            out = nxt
    return out


def quat_rotate_xyzw(q_xyzw, v):
    """쿼터니언 (x, y, z, w) 로 3D 벡터 v 회전."""
    x, y, z, w = (float(c) for c in q_xyzw)
    vx, vy, vz = (float(c) for c in v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return np.array([
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    ], dtype=float)


RETAIL_MIN_CONF = 0.35          # retail_config.yaml vision.confidence
RETAIL_MIN_BAND_POINTS = 30


def retail_top_pose(instances, item, depth, info, transform, dims):
    """판매품 검출들 → 대상의 (윗면 중심 x, y, z, 긴 변 yaw) in base_link. 확인 못 하면 ValueError.

    instances: [(class, mask, confidence)] · dims: (긴 변, 짧은 변, 높이).
    """
    fx, fy, cx, cy = (float(info.k[i]) for i in (0, 4, 2, 5))
    if fx <= 0 or fy <= 0:
        raise ValueError('invalid camera intrinsics')
    t, q = transform.translation, transform.rotation
    rotation = (q.x, q.y, q.z, q.w)
    matrix = np.stack([quat_rotate_xyzw(rotation, axis) for axis in np.eye(3)])
    origin = np.array([t.x, t.y, t.z], dtype=float)
    detections, clouds = [], []
    for cls, mask, conf in instances:
        ys, xs = np.nonzero(erode_mask(mask))
        ds = depth[ys, xs].astype(float)
        keep = np.isfinite(ds) & (ds > 0.2) & (ds < 5.0)
        if keep.sum() < RETAIL_MIN_BAND_POINTS:
            continue
        keep &= np.abs(ds - np.median(ds[keep])) <= 0.15          # 뒷배경 제외
        d = ds[keep]
        points = np.column_stack(((xs[keep] + 0.5 - cx) * d / fx, (ys[keep] + 0.5 - cy) * d / fy, d)) @ matrix + origin
        detections.append({'class': cls, 'confidence': conf, 'world': np.median(points, axis=0).tolist()})
        clouds.append(points)
    # 수평 선반 앞턱(높이 두께 < 3 cm) 오검출이 앞줄 가림으로 오판되지 않도록 먼저 제외
    valid_pairs = [(d, p) for d, p in zip(detections, clouds)
                   if float(np.percentile(p[:, 2], 98) - np.percentile(p[:, 2], 2)) >= 0.03]
    if not valid_pairs:
        raise ValueError('target not detected')
    v_dets, v_clouds = [d for d, _ in valid_pairs], [p for _, p in valid_pairs]
    height = dims[2]
    last_err = None
    for chosen in choose_detection(v_dets, item, (0.0, 0.0), min_conf=RETAIL_MIN_CONF, z_range=(-1.0, 2.0), return_all=True):
        points = v_clouds[next(i for i, d in enumerate(v_dets) if d is chosen)]
        top_z = float(np.percentile(points[:, 2], 98))
        band = points[(points[:, 2] > top_z - 0.65 * height) & (points[:, 2] < top_z - 0.15 * height)]
        if len(band) < RETAIL_MIN_BAND_POINTS:
            last_err = ValueError('not enough points to fit the footprint')
            continue
        try:
            fit = fit_footprint(band[:, :2], origin[:2], dims[:2])
            return float(fit['center'][0]), float(fit['center'][1]), top_z, float(fit['yaw_long'])
        except ValueError as exc:
            last_err = exc
    raise last_err or ValueError('not enough points to fit the footprint')


def toolbox_slot_region(depth, info, transform, slot, half_extent):
    """Project valid RGB-D pixels into the configured slot's map footprint."""
    fx, fy, cx, cy = (float(info.k[i]) for i in (0, 4, 2, 5))
    if fx <= 0 or fy <= 0:
        raise ValueError('invalid camera intrinsics for reserved slot')
    t, q = transform.translation, transform.rotation
    rotation = (q.x, q.y, q.z, q.w)
    rays = np.stack([quat_rotate_xyzw(rotation, axis)[:2] for axis in np.eye(3)])
    ys, xs = np.nonzero(np.isfinite(depth) & (depth > 0.05) & (depth < 5.0))
    distances = depth[ys, xs]
    camera_points = distances[:, None] * np.column_stack(
        ((xs + 0.5 - cx) / fx, (ys + 0.5 - cy) / fy, np.ones_like(distances)))
    points = camera_points @ rays + (t.x, t.y)
    region = np.zeros(depth.shape, dtype=bool)
    region[ys, xs] = np.all(np.abs(points - slot) <= half_extent, axis=1)
    return region


class _RobotTFChannel:
    """로봇별 namespace(/robotN/tf, /robotN/tf_static) 전용 TF 버퍼."""

    def __init__(self, node: Node, robot_id: str, cb_group):
        self.robot_id = robot_id
        self.capture_lock = threading.Lock()
        self.buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
        self._sub_tf = node.create_subscription(
            TFMessage, names.ns(robot_id, 'tf'), self._on_tf, TF_QOS, callback_group=cb_group,
        )
        self._sub_static = node.create_subscription(
            TFMessage, names.ns(robot_id, 'tf_static'), self._on_tf_static, TF_STATIC_QOS, callback_group=cb_group,
        )

    def _normalize(self, frame_id: str) -> str:
        f = frame_id.strip('/')
        prefix = f'{self.robot_id}/'
        return f[len(prefix):] if f.startswith(prefix) else f

    def _ingest(self, msg: TFMessage, is_static: bool):
        for t in msg.transforms:
            t.header.frame_id = self._normalize(t.header.frame_id)
            t.child_frame_id = self._normalize(t.child_frame_id)
            if is_static:
                self.buffer.set_transform_static(t, 'detect_server')
            else:
                self.buffer.set_transform(t, 'detect_server')

    def _on_tf(self, msg: TFMessage):
        self._ingest(msg, is_static=False)

    def _on_tf_static(self, msg: TFMessage):
        self._ingest(msg, is_static=True)

    def lookup(self, target_frame: str, source_frame: str, timeout_sec: float = 1.5, stamp=None):
        tgt = self._normalize(target_frame)
        src = self._normalize(source_frame)
        deadline = time.monotonic() + max(0.05, timeout_sec)
        last_err = None
        while time.monotonic() < deadline:
            try:
                return self.buffer.lookup_transform(tgt, src, Time.from_msg(stamp) if stamp is not None else Time())
            except Exception as exc:  # noqa: BLE001
                last_err = exc
                time.sleep(0.03)
        raise LookupError(f'TF 조회 실패 ({self.robot_id}: {tgt} <- {src}): {last_err}')


class DetectServer(Node):
    def __init__(self, predict_fn=None):
        super().__init__('detect_server')
        self.cb = ReentrantCallbackGroup()
        self.declare_parameter('weights', DEFAULT_WEIGHTS)
        self.declare_parameter('toolbox_weights', os.environ.get(MODEL_GROUPS['toolbox_AB']['env'], ''))
        self.declare_parameter('retail_weights', os.environ.get(MODEL_GROUPS['retail_3cls']['env'], ''))
        self.declare_parameter('stock_box_weights', '')
        self.declare_parameter('device', os.environ.get('SEG13_DEVICE', 'cpu'))
        self.declare_parameter('conf', 0.15)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('snapshot_timeout', float(load_timing()['detect']['snapshot_s']))
        self.declare_parameter('min_mask_pixels', 25)
        self.declare_parameter('preload_model', False)
        # Depth 테이블탑 폴백: all = #43 동작(모델 없음 + YOLO 미검출 둘 다) · model_missing = 모델 없을 때만 · off = 품목 식별 필수
        # 폴백은 위치만 찾고 품목 식별은 보장하지 않는다. 학습 모델 검증 뒤 model_missing/off 로 내린다.
        self.declare_parameter('depth_fallback', 'off')

        self._predict_fn = predict_fn
        self._tf_lock = threading.Lock()
        self._tf_channels = {}

        if self.get_parameter('preload_model').value and self._predict_fn is None:
            self._ensure_predictor(preload=True)

        demo_session = None
        if os.environ.get('REPAIR_DEMO_VISION') == '1':
            from .demo_session import DemoVisionSession

            demo_session = DemoVisionSession(self)
        for name, handler in (
            (names.DETECT, self._on_detect),
            (names.DETECT_WORKBENCH_TOOLBOX, self._on_workbench_toolbox),
            (names.DETECT_RETAIL_TOP, self._on_retail_top),
        ):
            self.create_service(Detect, name, demo_session.guard(handler) if demo_session else handler,
                                callback_group=self.cb)
        self.get_logger().info(
            f'DetectServer 대기 ({names.DETECT}) · weights={self._param_or_env("weights", MODEL_GROUPS["seg13"]["env"])} '
            f'· toolbox={self._param_or_env("toolbox_weights", MODEL_GROUPS["toolbox_AB"]["env"])} '
            f'· retail={self._param_or_env("retail_weights", MODEL_GROUPS["retail_3cls"]["env"])} '
            f'· device={self._device()} · depth_fallback={self.get_parameter("depth_fallback").value}'
        )

    def _param_or_env(self, param_name: str, env_key: str, default: str = '') -> str:
        val = str(self.get_parameter(param_name).value or '').strip()
        if val:
            return val
        return os.environ.get(env_key, default) if env_key else default

    def _device(self) -> str:
        val = str(self.get_parameter('device').value or '').strip()
        env_dev = os.environ.get('SEG13_DEVICE', '').strip()
        if env_dev and (not val or val == 'cpu'):
            return env_dev
        return val or 'cpu'

    def _ensure_predictor(self, preload: bool = False):
        if self._predict_fn is not None:
            return self._predict_fn
        from ..core import inference_engine

        weights = self._param_or_env('weights', MODEL_GROUPS['seg13']['env'], DEFAULT_WEIGHTS)
        device = self._device()
        if preload and os.path.isfile(weights):
            inference_engine._get(weights, device)
        self._predict_fn = inference_engine.predict
        return self._predict_fn

    def _get_tf_channel(self, robot_id: str) -> _RobotTFChannel:
        with self._tf_lock:
            ch = self._tf_channels.get(robot_id)
            if ch is None:
                ch = _RobotTFChannel(self, robot_id, self.cb)
                self._tf_channels[robot_id] = ch
            return ch

    def _capture_snapshot(self, robot_id: str, timeout_sec: float, toolbox=False, *, oblique=False, retail=False, stock=None, stock_front=False):
        lock = self._get_tf_channel(robot_id).capture_lock
        if not lock.acquire(blocking=False):
            raise ValueError(f'{robot_id}: capture busy')
        try:
            return self._capture_for_robot(robot_id, timeout_sec, toolbox, oblique=oblique, retail=retail, stock=stock, stock_front=stock_front)
        finally:
            lock.release()

    def _capture_for_robot(self, robot_id: str, timeout_sec: float, toolbox: bool, *, oblique=False, retail=False, stock=None, stock_front=False):
        """요청 시점에 /<robot_id>/wrist_cam/{rgb,depth,camera_info} 1세트를 수신하고 즉시 구독 해제."""
        request_ns = self.get_clock().now().nanoseconds
        if request_ns <= 0:
            raise ValueError('capture clock is not active')
        gate = CaptureGate(request_ns)
        lock = threading.Lock()
        ready = threading.Event()

        def make_cb(key):
            def _cb(msg):
                with lock:
                    gate.receive(key, msg)
                    if gate.snapshot is not None:
                        ready.set()
            return _cb

        sub_rgb = self.create_subscription(
            Image, names.ns(robot_id, 'wrist_cam/toolbox_rgb' if toolbox else names.ISAAC_WRIST_RGB), make_cb('rgb'), SENSOR_QOS, callback_group=self.cb,
        )
        sub_depth = self.create_subscription(
            Image, names.ns(robot_id, 'wrist_cam/toolbox_depth' if toolbox else names.ISAAC_WRIST_DEPTH), make_cb('depth'), SENSOR_QOS, callback_group=self.cb,
        )
        sub_info = self.create_subscription(
            CameraInfo, names.ns(robot_id, 'wrist_cam/toolbox_info' if toolbox else names.ISAAC_WRIST_INFO), make_cb('info'), SENSOR_QOS, callback_group=self.cb,
        )
        token = uuid4().hex
        mode = 'retail' if retail else 'oblique' if oblique else ('scan' if toolbox else 'top')
        if stock:
            mode = f'{"stock_front" if stock_front else "stock"}:{stock}'
        folded = threading.Event()
        result = []

        def on_status(msg):
            fields = msg.data.split()
            if len(fields) == 2 and fields[0] == token:
                result.append(fields[1])
                folded.set()

        observe = self.create_publisher(String, names.ns(robot_id, 'wrist_cam/toolbox_observe'), 10)
        status = self.create_subscription(String, names.ns(robot_id, 'wrist_cam/toolbox_status'),
                                          on_status, 10, callback_group=self.cb)
        try:
            deadline = time.monotonic() + max(0.1, float(timeout_sec))
            while not ready.is_set():
                left = deadline - time.monotonic()
                if left <= 0:
                    missing = sorted({'rgb', 'depth', 'info'} - gate.frames.keys())
                    msg = f'{robot_id} 손목 카메라 스냅샷 타임아웃 (미수신: {missing})'
                    self.get_logger().warning(msg)
                    raise TimeoutError(msg)
                if folded.is_set():
                    msg = f'{robot_id} observation ended before capture (status={result[-1] if result else "?"})'
                    self.get_logger().warning(msg)
                    raise ValueError(msg)
                observe.publish(String(data=f'{token} {mode}'))
                ready.wait(min(0.2, left))
            with lock:
                return gate.snapshot
        finally:
            self.destroy_subscription(sub_rgb)
            self.destroy_subscription(sub_depth)
            self.destroy_subscription(sub_info)
            try:
                observe.publish(String(data=f'{token} home'))
                detect_timing = load_timing()['detect']
                stow_timeout = float(detect_timing['toolbox_stow_s'] if toolbox else detect_timing['stow_s'])
                if not folded.wait(stow_timeout) or result[-1] != 'done':
                    raise TimeoutError('observation home unconfirmed')
            finally:
                self.destroy_subscription(status)
                self.destroy_publisher(observe)

    def _depth_tabletop_mask(self, depth: np.ndarray, info_msg, tf_msg, min_px: int):
        """seg13 YOLO 가중치가 없거나 다른 클래스용일 때, 실제 WristD455 Depth+TF로 작업대(평면) 위 물체 마스크를 추출한다."""
        fx, fy = float(info_msg.k[0]), float(info_msg.k[4])
        cx, cy = float(info_msg.k[2]), float(info_msg.k[5])
        if fx <= 1e-6 or fy <= 1e-6:
            return None
        valid_2d = np.isfinite(depth) & (depth > 0.15) & (depth < 2.20)
        ys, xs = np.nonzero(valid_2d)
        if len(xs) < max(80, min_px):
            return None
        ds = depth[ys, xs].astype(float)
        p_cam = np.column_stack([(xs + 0.5 - cx) * ds / fx, (ys + 0.5 - cy) * ds / fy, ds])

        tr = tf_msg.transform.translation
        rot = tf_msg.transform.rotation
        t_bc = np.array([tr.x, tr.y, tr.z], dtype=float)
        qx, qy, qz, qw = float(rot.x), float(rot.y), float(rot.z), float(rot.w)
        n_q = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if n_q > 1e-9:
            qx, qy, qz, qw = qx / n_q, qy / n_q, qz / n_q, qw / n_q
        R_bc = np.array([
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy)],
            [2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
            [2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ], dtype=float)
        pb = (R_bc @ p_cam.T).T + t_bc

        ws = (pb[:, 0] >= 0.40) & (pb[:, 0] <= 1.55) & (pb[:, 1] >= -0.75) & (pb[:, 1] <= 0.85) & (pb[:, 2] >= 0.35) & (pb[:, 2] <= 1.15)
        if int(ws.sum()) < max(80, min_px):
            return None
        zb = pb[ws, 2]
        hist, edges = np.histogram(zb, bins=np.arange(0.35, 0.96, 0.008))
        if len(hist) == 0 or int(hist.max()) < 40:
            return None
        k_mode = int(np.argmax(hist))
        z_table = 0.5 * (float(edges[k_mode]) + float(edges[k_mode + 1]))

        obj_sel = ws & (pb[:, 2] >= z_table + 0.008) & (pb[:, 2] <= z_table + 0.34)
        if int(obj_sel.sum()) < min_px:
            return None
        obj_xy = pb[obj_sel, :2]
        # 2cm 격자 최빈 픽셀 중심 반경 18cm 만 남기기 (배경 노이즈/먼 물체 분리)
        ix = np.floor(obj_xy[:, 0] / 0.03).astype(int)
        iy = np.floor(obj_xy[:, 1] / 0.03).astype(int)
        cells = {}
        for idx, (gx, gy) in enumerate(zip(ix, iy)):
            cells.setdefault((int(gx), int(gy)), []).append(idx)
        seed_cell = max(cells.values(), key=len)
        seed_xy = np.median(obj_xy[seed_cell], axis=0)
        keep_cluster = np.linalg.norm(obj_xy - seed_xy, axis=1) <= 0.18
        if int(keep_cluster.sum()) < min_px:
            return None

        mask = np.zeros(depth.shape[:2], dtype=bool)
        sel_idx = np.nonzero(obj_sel)[0][keep_cluster]
        mask[ys[sel_idx], xs[sel_idx]] = True
        return mask

    def _on_workbench_toolbox(self, req, res):
        if req.item not in ('toolbox_A', 'toolbox_B'):
            res.success = False
            return res
        return self._on_detect(req, res, workbench_toolbox=True)

    def _on_retail_top(self, req, res):
        """판매대 도크에서 병 · 전구박스 윗면 중심과 긴 축을 잰다. 확인 못 하면 success=False."""
        res.success = False
        robot_id, item = (req.robot_id or '').strip(), (req.item or '').strip()
        if not robot_id or item not in MODEL_GROUPS['retail_3cls']['classes']:
            self.get_logger().warn(f'잘못된 판매품 Detect 요청: robot_id={robot_id!r}, item={item!r}')
            return res
        weights = self._param_or_env('retail_weights', MODEL_GROUPS['retail_3cls']['env'])
        if not weights:
            self.get_logger().error('retail_3cls 모델 가중치가 설정되지 않았습니다')
            return res
        timeout_sec = float(self.get_parameter('snapshot_timeout').value)
        try:
            rgb_msg, depth_msg, info_msg = self._capture_snapshot(robot_id, timeout_sec, retail=True)
            rgb, depth = decode_rgb_image(rgb_msg), decode_depth_image(depth_msg)
            if depth.shape[:2] != rgb.shape[:2]:
                raise ValueError(f'RGB {rgb.shape[:2]} != Depth {depth.shape[:2]} 해상도 불일치')
            cam_frame = info_msg.header.frame_id or depth_msg.header.frame_id
            tf_msg = self._get_tf_channel(robot_id).lookup('base_link', cam_frame, timeout_sec=min(2.0, timeout_sec),
                                                           stamp=rgb_msg.header.stamp)
            predict = self._ensure_predictor()
            instances = []
            for cls in MODEL_GROUPS['retail_3cls']['classes']:    # 다른 품목이 앞을 가리는지도 봐야 한다
                _, _, meta = predict(rgb, cls, weights=weights, conf=float(self.get_parameter('conf').value),
                                     imgsz=int(self.get_parameter('imgsz').value),
                                     device=self._device(), select='all')
                instances += [(cls, mask, conf) for mask, conf in meta.get('instances', [])]
            x, y, z = (float(v) for v in ConfigLoader().load('assets.yaml')['assets'][item]['size_m'])
            px, py, pz, yaw = retail_top_pose(instances, item, depth, info_msg, tf_msg.transform,
                                              (max(x, y), min(x, y), z))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[{robot_id}] {item} 판매품 윗면 관측 실패: {exc}')
            return res
        pose = PoseStamped()
        pose.header.stamp = rgb_msg.header.stamp
        pose.header.frame_id = names.base_frame(robot_id)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = px, py, pz
        pose.pose.orientation.z = math.sin(0.5 * yaw)
        pose.pose.orientation.w = math.cos(0.5 * yaw)
        res.success, res.pose = True, pose
        self.get_logger().info(f'[{robot_id}] {item} 윗면 ({px:.3f}, {py:.3f}, {pz:.3f}) yaw={math.degrees(yaw):.1f}deg')
        return res

    def _on_stock_box(self, robot_id, item, res, *, front=False):
        """Match the surveyed stock target using RGB-D plane geometry in base_link."""
        timeout = float(self.get_parameter('snapshot_timeout').value)
        try:
            config = ConfigLoader()
            profile = config.load('manipulation/skills.yaml')['suction_transfers'][robot_id][item]
            obs_cfg = profile['observation']
            raw_candidates = obs_cfg.get('candidate_centers_m') or [obs_cfg['center_m']]
            expected_list = [np.asarray(c, dtype=float) for c in raw_candidates]
            tolerance = float(profile['observation_tolerance_m'])
            match_tol = (float(profile['stock_pick'].get('scan_match_tolerance_m', tolerance))
                         if front else tolerance)
            if (any(e.shape != (3,) or not np.isfinite(e).all() for e in expected_list)
                    or not 0 < tolerance < math.inf or not 0 < match_tol < math.inf):
                raise ValueError('stock observation target is not calibrated')
            size = config.load('assets.yaml')['assets'][item]['size_m']
            rgb_msg, depth_msg, info = self._capture_snapshot(robot_id, timeout, stock=item, stock_front=front)
            tf = self._get_tf_channel(robot_id)
            map_base = tf.lookup('map', 'base_link', timeout_sec=min(2.0, timeout),
                                 stamp=rgb_msg.header.stamp).transform
            origin = map_base.translation
            q_map = map_base.rotation
            heading = quat_rotate_xyzw((q_map.x, q_map.y, q_map.z, q_map.w), (1., 0., 0.))
            yaw = math.atan2(heading[1], heading[0])
            scan = location_xyyaw(config.load('locations.yaml'), profile['stock_pick']['location'])
            transformed_expected = []
            for exp in expected_list:
                e = exp.copy()
                map_x, map_y = offset_xy(*scan, e[0], e[1])
                e[:2] = offset_xy(0., 0., -yaw, map_x - origin.x, map_y - origin.y)
                transformed_expected.append(e)
            relative = scan[2] - yaw
            face_to_center = (np.array([math.cos(relative), math.sin(relative), 0.]) * size[0] / 2
                              if front else np.array([0., 0., -size[2] / 2]))
            frame = info.header.frame_id or depth_msg.header.frame_id
            transform = self._get_tf_channel(robot_id).lookup(
                'base_link', frame, timeout_sec=min(2.0, timeout), stamp=rgb_msg.header.stamp).transform
            t, q = transform.translation, transform.rotation
            optical_q = (q.x, q.y, q.z, q.w)
            # USD camera coordinates are right/up/back. ROS optical coordinates are right/down/forward.
            rotation = np.column_stack([quat_rotate_xyzw(optical_q, axis) for axis in np.diag([1., -1., -1.])])
            candidates = detect_horizontal_box(
                decode_depth_image(depth_msg), (t.x, t.y, t.z), rotation, info.k[0], info.k[4],
                size[1:] if front else size, tolerance=tolerance, plane_axis=0 if front else 2,
                rgb=decode_rgb_image(rgb_msg),
                principal_point=(info.k[2] - 0.5, info.k[5] - 0.5))
            centers = [np.asarray(face['center_world_m']) + face_to_center for face in candidates]
            chosen = None
            def _matches_target(center, exp):
                diff = center - exp
                if front:
                    # Front scan faces the shelf (-X): separate adjacent boxes tightly in Y (0.33 m min pitch)
                    # and shelf tiers in Z (0.52 m pitch), while tolerating AMCL longitudinal drift in X.
                    return abs(diff[0]) <= 0.28 and abs(diff[1]) <= 0.14 and abs(diff[2]) <= 0.08
                # Top scan at stock_dock also transforms expected via AMCL map->base_link; keep Y (< 0.165 m
                # half-pitch) and Z unambiguous while tolerating AMCL XY localization offset at the dock.
                return (
                    np.linalg.norm(diff) <= match_tol
                    or (abs(diff[0]) <= 0.28 and abs(diff[1]) <= 0.14 and abs(diff[2]) <= 0.08)
                )
            for exp in transformed_expected:
                matches = [center for center in centers if _matches_target(center, exp)]
                if matches and all(np.linalg.norm(center - matches[0]) <= match_tol for center in matches[1:]):
                    chosen = matches[0]
                    break
            if chosen is None:
                d_arr = decode_depth_image(depth_msg)
                fin = d_arr[np.isfinite(d_arr) & (d_arr > 0.05)]
                d_info = f'{float(fin.min()):.2f}..{float(fin.max()):.2f}m ({len(fin)}px)' if len(fin) else 'empty'
                raise ValueError(
                    f'stock target is absent or ambiguous '
                    f'(front={front}, n_cand={len(candidates)}, '
                    f'match_tol={match_tol:.3f}, expected={[np.round(e, 3).tolist() for e in transformed_expected]}, '
                    f'centers={[np.round(c, 3).tolist() for c in centers[:6]]}, '
                    f'cam={np.round([t.x, t.y, t.z], 3).tolist()}, depth={d_info}, '
                    f'map_base=({origin.x:.3f},{origin.y:.3f},{yaw:.3f}))'
                )
            self.get_logger().info(
                f'[{robot_id}] {item} (front={front}) matched center={np.round(chosen, 3).tolist()} '
                f'from {len(candidates)} candidates'
            )
            pose = PoseStamped()
            pose.header.stamp = rgb_msg.header.stamp
            pose.header.frame_id = names.base_frame(robot_id)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, chosen)
            pose.pose.orientation.w = 1.0
            res.success, res.pose = True, pose
        except Exception as exc:
            self.get_logger().warn(f'[{robot_id}] {item}: RGB-D stock detection failed: {exc}')
        return res

    def _on_detect(self, req, res, *, workbench_toolbox=False):
        robot_id = (req.robot_id or '').strip()
        item, sep, slot_id = (req.item or '').strip().partition(':')
        res.success = False
        if not robot_id or not item:
            self.get_logger().warn(f'잘못된 Detect 요청: robot_id={robot_id!r}, item={item!r}')
            return res

        if item in ('stock_box_s', 'stock_box_l'):
            if workbench_toolbox or (sep and slot_id != 'scan'):
                return res
            return self._on_stock_box(robot_id, item, res, front=bool(sep))

        slot = None
        if sep:
            cfg = ConfigLoader()
            slot = slot_specs(cfg.load('toolbox_slots.yaml')).get(slot_id)
            if workbench_toolbox or slot is None or slot['item'] != item:
                self.get_logger().warn(f'잘못된 공구상자 슬롯 요청: {req.item!r}')
                return res
        weights = str(self.get_parameter('weights').value) or DEFAULT_WEIGHTS
        target = resolve_item_model(
            item,
            legacy_weights=weights,
            toolbox_weights=self.get_parameter('toolbox_weights').value or os.environ.get(MODEL_GROUPS['toolbox_AB']['env'], ''),
            retail_weights=self.get_parameter('retail_weights').value or os.environ.get(MODEL_GROUPS['retail_3cls']['env'], ''),
            stock_weights=self.get_parameter('stock_box_weights').value
            or os.environ.get(MODEL_GROUPS.get('stock_boxes', {}).get('env', ''), ''),
        )
        if target is None:
            supported = sorted(set(ITEM_TO_MODEL) | set(ITEM_TO_SEG13))
            self.get_logger().warn(f'매핑되지 않은 품목: {item} (지원: {supported})')
            return res
        model_group, weights, seg_cls = target
        if not weights:
            self.get_logger().error(f'{item}({seg_cls}) 모델 가중치가 설정되지 않았습니다: {model_group}')
            return res

        toolbox = model_group == 'toolbox_AB'
        if toolbox:
            self.get_logger().info(f'TOOLBOX_DETECT {robot_id} model={weights} class={seg_cls}')
        tf_ch = self._get_tf_channel(robot_id)
        timeout_sec = float(self.get_parameter('snapshot_timeout').value)
        try:
            if workbench_toolbox:
                rgb_msg, depth_msg, info_msg = self._capture_snapshot(robot_id, timeout_sec, oblique=True)
            else:
                rgb_msg, depth_msg, info_msg = self._capture_snapshot(robot_id, timeout_sec, toolbox=toolbox)
            rgb = decode_rgb_image(rgb_msg)
            depth = decode_depth_image(depth_msg)
            if depth.shape[:2] != rgb.shape[:2]:
                raise ValueError(f'RGB {rgb.shape[:2]} != Depth {depth.shape[:2]} 해상도 불일치')

            cam_frame = info_msg.header.frame_id or depth_msg.header.frame_id or 'd455_camera_optical_frame'
            tf_msg = tf_ch.lookup('base_link', cam_frame, timeout_sec=min(2.0, timeout_sec),
                                  stamp=rgb_msg.header.stamp)

            conf_floor = float(self.get_parameter('conf').value)
            imgsz = int(self.get_parameter('imgsz').value)
            device = self._device()
            min_px = int(self.get_parameter('min_mask_pixels').value)
            fallback = str(self.get_parameter('depth_fallback').value).strip().lower()
            if item in ITEM_TO_MODEL:
                fallback = 'off'  # A split model must identify the requested class.

            det_mode = 'yolo-seg'
            mask = None
            conf = 0.0
            selection = {}
            reserved = slot is not None
            if slot is not None or (toolbox and not workbench_toolbox):
                try:
                    if slot is None:
                        # Both tool racks hold the same toolbox classes and are visible from the scan pose.
                        # An unreserved request targets the scene's own item, so restrict it to that slot.
                        cfg = ConfigLoader()
                        slot = default_slot(cfg.load('toolbox_slots.yaml'), item)
                    if slot is not None:
                        tf_map = tf_ch.lookup('map', cam_frame, timeout_sec=min(2.0, timeout_sec),
                                              stamp=rgb_msg.header.stamp)
                        dimensions = np.asarray(cfg.load('assets.yaml')['assets'][item]['size_m'][:2])
                        margin = cfg.load('manipulation/observation_profiles.yaml')['profiles']['toolbox_front']['slot_observation_margin_m']
                        selection['region'] = toolbox_slot_region(depth, info_msg, tf_map.transform, slot['xy'],
                                                                  dimensions / 2 + margin)
                except Exception as region_exc:
                    if reserved:
                        raise
                    self.get_logger().warn(
                        f'[{robot_id}] {item}: 기본 슬롯 영역 계산 실패({region_exc}) → 영역 제한 없이 검출')
            try:
                predict_fn = self._ensure_predictor()
                mask_pred, conf, _meta = predict_fn(
                    rgb, seg_cls, weights=weights, conf=conf_floor, imgsz=imgsz, device=device, **selection,
                )
                mask = np.asarray(mask_pred, dtype=bool)
            except (ValueError, FileNotFoundError, ModuleNotFoundError, ImportError) as y_exc:
                if fallback == 'off':
                    self.get_logger().warn(f'[{robot_id}] YOLO({seg_cls}) 사용 불가({y_exc}) · depth_fallback=off → 미검출')
                    return res
                # seg13 가중치 미설치 또는 다른 프로젝트용 모델일 때 실제 손목 D455 Depth 테이블탑 세그멘테이션으로 자동 전환
                self.get_logger().warn(f'[{robot_id}] YOLO({seg_cls}) 사용 불가({y_exc}) → Depth 테이블탑 3D 인식 폴백')
                det_mode = 'depth-tabletop'
                mask = self._depth_tabletop_mask(depth, info_msg, tf_msg, min_px)
                conf = 0.85 if mask is not None else 0.0

            if mask is None or int(mask.sum()) < min_px:
                if det_mode == 'yolo-seg' and fallback == 'all':
                    # YOLO가 0px를 반환한 경우(저조도 등)에도 테이블탑 Depth 상에 물체가 있으면 1회 보완 탐지
                    depth_mask = self._depth_tabletop_mask(depth, info_msg, tf_msg, min_px)
                    if depth_mask is not None and int(depth_mask.sum()) >= min_px:
                        mask = depth_mask
                        det_mode = 'depth-tabletop-fallback'
                        conf = 0.80
                        self.get_logger().warn(f'[{robot_id}] {item}: YOLO 미검출 → Depth 폴백(품목 식별 미보장)')
                if mask is None or int(mask.sum()) < min_px:
                    px_cnt = 0 if mask is None else int(mask.sum())
                    self.get_logger().warn(
                        f'[{robot_id}] {item}({seg_cls}) 미검출: mask_px={px_cnt} < {min_px}'
                    )
                    return res

            core = erode_mask(mask, iterations=1)
            ys, xs = np.nonzero(core)
            ds = depth[ys, xs].astype(float)
            valid = np.isfinite(ds) & (ds > 0.05) & (ds < 5.0)
            if not np.any(valid):
                self.get_logger().warn(f'[{robot_id}] {item} 마스크 내 유효 depth 없음')
                return res

            xs_v, ys_v, ds_v = xs[valid], ys[valid], ds[valid]
            if model_group == 'toolbox_AB':
                near = np.abs(ds_v - np.median(ds_v)) <= 0.10
                xs_v, ys_v, ds_v = xs_v[near], ys_v[near], ds_v[near]
                if len(ds_v) < min_px:
                    raise ValueError('공구상자 마스크의 일관된 깊이 픽셀 부족')
            fx, fy = float(info_msg.k[0]), float(info_msg.k[4])
            cx, cy = float(info_msg.k[2]), float(info_msg.k[5])
            if fx <= 1e-6 or fy <= 1e-6:
                raise ValueError(f'유효하지 않은 CameraInfo K: {list(info_msg.k)}')

            # 마스크 내 전체 유효 Depth 픽셀을 카메라 3D 점군으로 역투영 → base_link 변환 후 3D 중심 및 2D PCA 주축(yaw) 산출
            p_cam_all = np.column_stack([
                (xs_v + 0.5 - cx) * ds_v / fx,
                (ys_v + 0.5 - cy) * ds_v / fy,
                ds_v,
            ])

            tr = tf_msg.transform.translation
            rot = tf_msg.transform.rotation
            t_bc = np.array([tr.x, tr.y, tr.z], dtype=float)
            qx, qy, qz, qw = float(rot.x), float(rot.y), float(rot.z), float(rot.w)
            n_q = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
            if n_q > 1e-9:
                qx, qy, qz, qw = qx / n_q, qy / n_q, qz / n_q, qw / n_q
            R_bc = np.array([
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy)],
                [2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
                [2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)],
            ], dtype=float)
            p_base_all = (R_bc @ p_cam_all.T).T + t_bc
            p_base = np.median(p_base_all, axis=0)
            if not np.all(np.isfinite(p_base)):
                raise ValueError(f'변환 좌표 비유한값: {p_base}')

            if model_group == 'toolbox_AB':
                # PR #106 filters the front-face center before shifting half the body depth.
                if conf < 0.35 or len(ds_v) < 30:
                    raise ValueError('toolbox confidence or depth support below scan threshold')
                if not workbench_toolbox:
                    # Only the front-face observation needs the half-depth correction.
                    forward = R_bc[:2, 2]
                    norm = float(np.linalg.norm(forward))
                    if norm < 1e-6:
                        raise ValueError('toolbox optical forward axis invalid')
                    p_base[:2] += 0.055 * forward / norm

            yaw_base = 0.0
            if len(p_base_all) >= 12:
                xy_c = p_base_all[:, :2] - p_base_all[:, :2].mean(axis=0)
                cov = np.cov(xy_c.T)
                if np.all(np.isfinite(cov)):
                    ew, ev = np.linalg.eigh(cov)
                    u_b = ev[:, int(np.argmax(ew))]
                    yaw_base = float(math.atan2(float(u_b[1]), float(u_b[0])))

            pose = PoseStamped()
            pose.header.stamp = rgb_msg.header.stamp
            pose.header.frame_id = names.base_frame(robot_id)
            pose.pose.position.x = float(p_base[0])
            pose.pose.position.y = float(p_base[1])
            pose.pose.position.z = float(p_base[2])
            pose.pose.orientation.z = float(math.sin(0.5 * yaw_base))
            pose.pose.orientation.w = float(math.cos(0.5 * yaw_base))

            res.success = True
            res.pose = pose
            self.get_logger().info(
                f'[{robot_id}] {item}({model_group}:{seg_cls}) 검출 성공[{det_mode}]: conf={conf:.3f}, px={int(mask.sum())}, '
                f'base_xyz=({p_base[0]:.3f}, {p_base[1]:.3f}, {p_base[2]:.3f}), yaw={math.degrees(yaw_base):.1f}deg'
            )
            return res
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[{robot_id}] {item}({seg_cls}) Detect 실패: {exc}')
            res.success = False
            return res


def main():
    rclpy.init()
    node = DetectServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
