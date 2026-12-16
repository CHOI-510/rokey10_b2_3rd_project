"""TF(map→base_link) 기반 로봇 위치와 freshness 판정.

lookup 성공만으로는 새 위치로 보지 않는다 (TF Buffer 는 마지막 값을 계속 돌려준다).
  - transform stamp 를 /clock 의 sim time 과 비교
  - stamp 가 wall time 기준으로도 계속 전진해야 함 (clock 이 멈추면 age 가 고정되므로)
  - /clock 은 값이 바뀔 때만 진행으로 본다 (같은 값을 반복 발행하는 pause 도 clock_stopped)
  - require_odom 이면 odometry/filtered 도 같은 기준으로 최신이어야 함 (TF 만 살아 있는 경우)
  - 초기 측위(amcl_pose 1건 · frame map)가 있어야 함. clock 이 뒤로 가면 다시 요구
operations/repair_control/tf_pose.py 와 repair_rmf/tf_pose.py 는 같은 내용이다 (별도 저장소라 복사).
"""
import math
import time

MAX_AGE_SEC = 0.5        # sim time
WALL_TIMEOUT_SEC = 1.0   # monotonic wall time
FUTURE_TOL_SEC = 0.2
STILL_LINEAR = 0.02      # m/s · 정지 판정에만 사용. Isaac 정지 잡음은 미실측
STILL_ANGULAR = 0.05     # rad/s


class TfPose:
    def __init__(self, max_age=MAX_AGE_SEC, wall_timeout=WALL_TIMEOUT_SEC, wall=time.monotonic,
                 require_odom=False):
        self.max_age, self.wall_timeout, self.wall = max_age, wall_timeout, wall
        self.require_odom = require_odom
        self.epoch = 0
        self.clock = None
        self.clock_wall = -math.inf
        self._reset()

    def _reset(self):
        self.stamp, self.pose, self.advanced, self.localized = None, None, -math.inf, False
        self.odom_stamp, self.speed, self.odom_advanced = None, None, -math.inf

    def on_clock(self, t) -> bool:
        """True = clock 이 뒤로 감 (TF Buffer 도 비워야 함)."""
        back = self.clock is not None and t < self.clock
        if back:
            self.epoch += 1
            self._reset()
        if t != self.clock:
            self.clock, self.clock_wall = t, self.wall()
        return back

    def on_localization(self, frame):
        if frame == 'map':
            self.localized = True

    def update(self, stamp, x, y, yaw):
        if not all(map(math.isfinite, (stamp, x, y, yaw))):
            return
        if self.stamp is None or stamp > self.stamp:       # 같은 값을 다시 읽은 것은 갱신이 아님
            self.stamp, self.pose, self.advanced = stamp, (x, y, yaw), self.wall()

    def on_odom(self, stamp, linear, angular):
        if not all(map(math.isfinite, (stamp, linear, angular))):
            return
        if self.odom_stamp is None or stamp > self.odom_stamp:
            self.odom_stamp, self.speed, self.odom_advanced = stamp, (linear, angular), self.wall()

    def moving(self) -> bool:
        """require_odom 일 때 속도가 임계 초과이거나 알 수 없으면 True."""
        if not self.require_odom:
            return False
        if self.speed is None:
            return True
        linear, angular = self.speed
        return not (linear <= STILL_LINEAR and angular <= STILL_ANGULAR)

    def stale_reason(self) -> str:
        """'' 이면 최신."""
        if not self.localized:
            return 'not_localized'
        if self.clock is None or self.wall() - self.clock_wall > self.wall_timeout:
            return 'clock_stopped'
        if self.pose is None:
            return 'no_tf'
        if not -FUTURE_TOL_SEC <= self.clock - self.stamp <= self.max_age:
            return 'tf_stale'
        if self.wall() - self.advanced > self.wall_timeout:
            return 'tf_not_advancing'
        if self.require_odom:
            if self.odom_stamp is None:
                return 'no_odom'
            if (not -FUTURE_TOL_SEC <= self.clock - self.odom_stamp <= self.max_age
                    or self.wall() - self.odom_advanced > self.wall_timeout):
                return 'odom_stale'
        return ''

    def diagnostics(self) -> dict:
        """Return each clock domain separately; diagnostics never relax freshness."""
        now = self.wall()

        def elapsed(value):
            return None if not math.isfinite(value) else round(now - value, 3)

        sim_age = None if self.clock is None or self.stamp is None else round(self.clock - self.stamp, 3)
        odom_age = None if self.clock is None or self.odom_stamp is None else round(self.clock - self.odom_stamp, 3)
        return {
            'reason': self.stale_reason(),
            'tf_stamp_sec': self.stamp,
            'sim_now_sec': self.clock,
            'sim_age_sec': sim_age,
            'wall_since_clock_sec': elapsed(self.clock_wall),
            'wall_since_tf_sec': elapsed(self.advanced),
            'odom_stamp_sec': self.odom_stamp,
            'odom_sim_age_sec': odom_age,
            'wall_since_odom_sec': elapsed(self.odom_advanced),
            'speed_m_s_rad_s': self.speed,
        }

    def get(self):
        """최신 (x, y, yaw) · 아니면 None."""
        return None if self.stale_reason() else self.pose


def attach(node, robot_id, callback_group=None, require_odom=False) -> TfPose:
    """/<robot>/tf · tf_static · /clock · amcl_pose(측위 확인) · odometry/filtered 를 구독해 TfPose 를 갱신한다."""
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer

    state, buf = TfPose(require_odom=require_odom), Buffer()
    latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    group = {} if callback_group is None else {'callback_group': callback_group}

    def on_clock(msg):
        if state.on_clock(msg.clock.sec + msg.clock.nanosec * 1e-9):
            buf.clear()

    def on_tf(msg, static):
        for t in msg.transforms:
            (buf.set_transform_static if static else buf.set_transform)(t, 'tf_pose')
        try:
            t = buf.lookup_transform('map', 'base_link', Time())
        except Exception:
            return
        q, p = t.transform.rotation, t.transform.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        state.update(t.header.stamp.sec + t.header.stamp.nanosec * 1e-9, p.x, p.y, yaw)

    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data, **group)
    node.create_subscription(TFMessage, f'/{robot_id}/tf', lambda m: on_tf(m, False), 100, **group)
    node.create_subscription(TFMessage, f'/{robot_id}/tf_static', lambda m: on_tf(m, True), latched, **group)
    node.create_subscription(PoseWithCovarianceStamped, f'/{robot_id}/amcl_pose',
                             lambda m: state.on_localization(m.header.frame_id), latched, **group)
    if require_odom:
        def on_odom(m):
            t, v = m.header.stamp, m.twist.twist
            state.on_odom(t.sec + t.nanosec * 1e-9, math.hypot(v.linear.x, v.linear.y), abs(v.angular.z))
        node.create_subscription(Odometry, f'/{robot_id}/odometry/filtered', on_odom,
                                 qos_profile_sensor_data, **group)
    return state
