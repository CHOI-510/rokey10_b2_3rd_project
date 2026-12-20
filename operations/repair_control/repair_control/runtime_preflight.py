"""Live readiness for reservations control, evaluated independently for each robot."""

import json
import math
import time

from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

from repair_common import names
from repair_common.config_loader import ConfigLoader, load_timing


class RuntimePreflight:
    def __init__(self, node, robot, cb):
        config = ConfigLoader().load('safety/runtime_preflight.yaml')
        wall_age = float(load_timing().get('sensor_freshness_s', {}).get('wall_age_s', 0.35))
        self.node, self.robot = node, robot
        self.timeout = max(float(config['freshness_wall_s']), wall_age)
        self.max_variance = config['max_pose_xy_variance_m2']
        self.recovery_stop_speed = config['recovery_stop_speed_mps']
        self.recovery_stop_turn = config['recovery_stop_turn_radps']
        self.samples = {}
        self.recovery_load = None
        self.drive = None
        self.drive_reason = 'no gate reply'
        self.duplicate_move_server = False
        self.pending = None
        self.sent = 0.0
        self.drive_client = node.create_client(
            Trigger, names.ns(robot.id, 'move_to_server/drive_ready'), callback_group=cb)
        self.amcl_update = node.create_client(
            Empty, names.ns(robot.id, 'request_nomotion_update'), callback_group=cb)
        self.amcl_pending = None
        self.amcl_sent = 0.0
        self.pub = node.create_publisher(String, names.ns(robot.id, 'runtime_preflight'), 10)
        node.create_subscription(String, names.ns(robot.id, 'arm_readiness'), self._arm, 10, callback_group=cb)
        node.create_subscription(LaserScan, names.ns(robot.id, 'scan'), self._scan,
                                 qos_profile_sensor_data, callback_group=cb)
        # Both existing navigation backends supply one of these odometry streams.
        for topic in (names.ISAAC_ODOM, 'odometry/filtered'):
            node.create_subscription(
                Odometry, names.ns(robot.id, topic),
                lambda msg, topic=topic: self._recovery_odom(topic, msg),
                qos_profile_sensor_data, callback_group=cb,
            )
        node.create_timer(config['poll_period_wall_s'], self._poll, callback_group=cb,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _sample(self, name, stamp, valid):
        if not math.isfinite(stamp) or stamp <= 0:
            return
        now = time.monotonic()
        previous = self.samples.get(name)
        if previous and stamp <= previous[0]:
            if stamp < previous[0]:
                self.samples[name] = (stamp, now, False)
            return
        self.samples[name] = (stamp, now, bool(valid))

    @staticmethod
    def _stamp(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    def pose(self, msg):
        covariance = msg.pose.covariance
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self._sample('localization', self._stamp(msg.header),
                     msg.header.frame_id == 'map'
                     and all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w))
                     and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) < .01
                     and all(0 <= covariance[i] <= self.max_variance for i in (0, 7)))

    def _scan(self, msg):
        self._sample('scan', self._stamp(msg.header),
                     bool(msg.header.frame_id) and any(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                                                      for r in msg.ranges))

    def _arm(self, msg):
        try:
            data = json.loads(msg.data)
            identified = (data['robot'] == self.robot.id and data['model'] == 'ur10e_mobile'
                          and data['hardware'] == self.robot.hardware)
            idle_stowed = (identified and len(data['joints_rad']) == 6 and all(map(math.isfinite, data['joints_rad']))
                     and (data['hardware'] == 'suction' or math.isfinite(data['finger_rad']))
                     and data['stowed'] is True and data['busy'] is False)
            self._sample('arm', data['sim_time'], idle_stowed and data['load'] == 'empty')
            self._sample('recovery_arm', data['sim_time'],
                         idle_stowed and data.get('recovery_idle') is True)
            if self.samples.get('recovery_arm', (None,))[0] == data['sim_time']:
                self.recovery_load = (data['sim_time'], data.get('load'), data.get('item_id', ''))
            if identified and data['load'] in ('empty', 'tray', 'gripper', 'unconfirmed'):
                self._sample('arm_load', data['sim_time'], True)
                if self.samples.get('arm_load', (None,))[0] == data['sim_time']:
                    self.arm_load = data['load']
        except (ValueError, KeyError, TypeError):
            self.samples.pop('arm', None)
            self.samples.pop('arm_load', None)
            self.samples.pop('recovery_arm', None)

    def _recovery_odom(self, topic, msg):
        twist = msg.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        turn = abs(twist.angular.z)
        self._sample(topic, self._stamp(msg.header),
                     speed <= self.recovery_stop_speed and turn <= self.recovery_stop_turn)

    def recovery_ready(self, since):
        now = time.monotonic()
        for key in ('localization', 'scan', 'recovery_arm'):
            sample = self.samples.get(key)
            if not sample or not sample[2] or now - sample[1] > self.timeout:
                return False
        odom = [self.samples.get(topic) for topic in (names.ISAAC_ODOM, 'odometry/filtered')]
        fresh = [sample for sample in odom if sample and sample[1] > since and now - sample[1] <= self.timeout]
        if not fresh or any(not sample[2] for sample in fresh):
            return False
        arm = self.samples['recovery_arm']
        return bool(arm[1] > since
                    and not self.duplicate_move_server and self.drive and self.drive[0]
                    and self.drive[1] > since and now - self.drive[1] <= self.timeout)

    def recovery_load_matches(self, load, item):
        arm = self.samples.get('recovery_arm')
        return bool(arm and self.recovery_load == (arm[0], load, item))

    def observed_load(self):
        """Recent executor load for operator diagnostics."""
        sample = self.samples.get('arm_load')
        if sample and sample[2] and time.monotonic() - sample[1] <= self.timeout:
            return self.arm_load
        return None

    def reasons(self):
        now = time.monotonic()
        missing = []
        for key in ('localization', 'scan', 'arm'):
            current = self.samples.get(key)
            if not current or not current[2] or now - current[1] > self.timeout:
                missing.append(key)
        if not self.drive or not self.drive[0] or now - self.drive[1] > self.timeout:
            missing.append('drive_ready')
        if self.duplicate_move_server:
            missing.append('duplicate_move_server')
        if not self.robot.online() or not self.node.detector.cli.service_is_ready():
            missing.append('interfaces')
        if self.node.estop or not self.robot.arm_safe or self.robot.control_override or self.robot.holding:
            missing.append('control_or_load')
        return missing

    def _refresh_localization(self, now):
        # AMCL skips pose publication while the base remains below its motion thresholds.
        # Ask AMCL to process a live scan before the last pose expires.
        if self.amcl_pending is not None:
            if not self.amcl_pending.done() and now - self.amcl_sent <= self.timeout:
                return
            self.amcl_pending.cancel()
            self.amcl_pending = None
        scan = self.samples.get('scan')
        pose = self.samples.get('localization')
        refresh_period = self.timeout / 2
        if (scan and scan[2] and now - scan[1] <= self.timeout
                and (not pose or now - pose[1] >= refresh_period)
                and now - self.amcl_sent >= refresh_period and self.amcl_update.service_is_ready()):
            self.amcl_sent = now
            self.amcl_pending = self.amcl_update.call_async(Empty.Request())

    def refresh_drive_ready(self, wait_s: float = 0.8) -> bool:
        """Synchronously refresh drive_ready on a worker thread right after MoveTo finishes."""
        if not self.drive_client.service_is_ready():
            return False
        sent = time.monotonic()
        fut = self.drive_client.call_async(Trigger.Request())
        deadline = sent + max(0.1, wait_s)
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return False
        try:
            resp = fut.result()
        except Exception:
            return False
        ok = bool(resp and resp.success)
        self.drive = (ok, time.monotonic())
        self.drive_reason = resp.message if resp else 'drive_ready refresh failed'
        return ok

    def _poll(self):
        now = time.monotonic()
        nodes = self.node.get_node_names_and_namespaces()
        self.duplicate_move_server = nodes.count(('move_to_server', f'/{self.robot.id}')) > 1
        self._refresh_localization(now)
        if self.pending is not None:
            if self.pending.done() or now - self.sent > self.timeout:
                try:
                    response = self.pending.result() if self.pending.done() else None
                except Exception:
                    response = None
                self.drive = (bool(response and response.success), self.sent)
                self.drive_reason = response.message if response else 'drive_ready request timed out'
                self.pending = None
        if self.pending is None and self.drive_client.service_is_ready():
            self.sent = now
            self.pending = self.drive_client.call_async(Trigger.Request())
        reasons = self.reasons()
        self.pub.publish(String(data=json.dumps({
            'robot': self.robot.id, 'state': 'BLOCKED' if reasons else 'READY', 'reasons': reasons,
            'drive_reason': self.drive_reason,
            'samples': {key: {'stamp_s': sample[0], 'wall_age_s': round(now - sample[1], 3),
                              'valid': sample[2]} for key, sample in self.samples.copy().items()},
        })))
