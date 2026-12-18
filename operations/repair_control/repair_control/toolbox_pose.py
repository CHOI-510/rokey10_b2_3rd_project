"""Current map pose for the two stopped toolbox supply checkpoints."""

import math
import threading
import time


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def current_pose(transform, sim_now_ns):
    stamp = stamp_ns(transform.header.stamp)
    # Nav2 AMCL can postdate map->odom by its 0.35 s transform_tolerance.
    if stamp <= 0 or not -400_000_000 <= sim_now_ns - stamp <= 500_000_000:
        return None
    p, q = transform.transform.translation, transform.transform.rotation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-9 or not all(map(math.isfinite, (p.x, p.y, p.z))):
        return None
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    return p.x, p.y, math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class ToolboxPose:
    def __init__(self, node, cb):
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        from tf2_msgs.msg import TFMessage
        from tf2_ros import Buffer, TransformException

        self._buffers = {rid: Buffer() for rid in node.robots}
        self._time = Time
        self._lookup_error = TransformException
        self._lock = threading.Lock()
        self._sim_ns = None
        self._clock_advanced = -math.inf
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Clock, '/clock', self._clock, qos_profile_sensor_data, callback_group=cb)
        for rid in self._buffers:
            node.create_subscription(TFMessage, f'/{rid}/tf',
                                     lambda msg, r=rid: self._ingest(r, msg, False), 100, callback_group=cb)
            node.create_subscription(TFMessage, f'/{rid}/tf_static',
                                     lambda msg, r=rid: self._ingest(r, msg, True), static_qos, callback_group=cb)

    def _clock(self, msg):
        t = stamp_ns(msg.clock)
        with self._lock:
            if self._sim_ns is not None and t < self._sim_ns:
                for buf in self._buffers.values():
                    buf.clear()
            if t != self._sim_ns:
                self._clock_advanced = time.monotonic()
            self._sim_ns = t

    def _ingest(self, rid, msg, static):
        prefix = f'{rid}/'
        with self._lock:
            buf = self._buffers[rid]
            put = buf.set_transform_static if static else buf.set_transform
            for t in msg.transforms:
                t.header.frame_id = t.header.frame_id.lstrip('/').removeprefix(prefix)
                t.child_frame_id = t.child_frame_id.lstrip('/').removeprefix(prefix)
                put(t, 'toolbox_pose')

    def lookup(self, rid):
        with self._lock:
            # Wall time is only a clock liveness check. TF age uses /clock stamps.
            if not self._sim_ns or time.monotonic() - self._clock_advanced > 1.0:
                return None
            try:
                transform = self._buffers[rid].lookup_transform('map', 'base_link', self._time())
            except self._lookup_error:
                return None
            return current_pose(transform, self._sim_ns)


def wait_for_pose(lookup, check, *, attempts=None, delay=None, sleep=time.sleep):
    """Bound wait on wall time while checking cancellation before using a pose."""
    if attempts is None or delay is None:
        from repair_common.config_loader import load_timing
        pw = load_timing()['pose_wait']
        attempts = int(pw['attempts']) if attempts is None else attempts
        delay = float(pw['delay_s']) if delay is None else delay
    for attempt in range(attempts):
        check()
        pose = lookup()
        check()
        if pose is not None:
            return pose
        if attempt + 1 < attempts:
            sleep(delay)
    return None
