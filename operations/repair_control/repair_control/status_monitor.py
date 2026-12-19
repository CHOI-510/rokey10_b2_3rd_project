"""로봇 위치 구독 · 배터리 갱신 · SystemStatus 발행 (2 Hz) · 통계는 5초마다 DB 에서."""
import json
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from repair_interfaces.msg import Capability, EventEntry, LocationState, RobotState, SystemStatus
from std_msgs.msg import String

from repair_common import names

from .capabilities import supports_toolbox_cleanup
from .scenarios import retail_supply


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class StatusMonitor:
    def __init__(self, node, cb, period: float = 0.5):
        self.node = node
        self.period = period
        self.pub = node.create_publisher(SystemStatus, names.SYSTEM_STATUS, 10)
        self.priority_pub = node.create_publisher(String, '/control/encounter_priorities', 10)
        for rid, r in node.robots.items():
            node.create_subscription(
                PoseWithCovarianceStamped, names.ns(rid, names.ROBOT_POSE),
                lambda m, r=r: self._on_pose(r, m), 10, callback_group=cb)
        node.create_timer(period, self._tick, callback_group=cb)
        self._stats, self._stats_at = {}, 0.0

    def _on_pose(self, robot, msg):
        if runtime := getattr(robot, 'runtime_preflight', None):
            runtime.pose(msg)
        p = msg.pose.pose
        robot.x, robot.y = p.position.x, p.position.y
        robot.yaw = yaw_from_quat(p.orientation)
        q = p.orientation
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        pose = (p.position.x, p.position.y, yaw_from_quat(q))
        valid = (msg.header.frame_id == 'map' and stamp > 0
                 and all(math.isfinite(v) for v in (*pose, q.x, q.y, q.z, q.w))
                 and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 0.01)
        robot.map_pose_sample = (time.monotonic(), stamp, *pose) if valid else None

    def _tick(self):
        n = self.node
        for r, kind in n.battery.update(n.robots.values(), self.period) or []:
            if kind == 'low':
                n.events.warn(f'배터리 {r.battery:.0f}% · 자동 배정 기준({n.battery.assign_min:.0f}%) 미만 · '
                              '지금 작업 끝나면 충전소에서 충전', robot_id=r.id)
            else:
                n.events.info(f'배터리 {r.battery:.0f}% · 다시 자동 배정 가능', robot_id=r.id)
        msg = SystemStatus()
        msg.stamp = n.get_clock().now().to_msg()
        msg.estop = n.estop
        msg.robots = [r.to_msg() for r in n.robots.values()]
        msg.tasks = n.tasks.to_msgs()
        recoveries = getattr(n, 'operator_recoveries', None)
        if recoveries is not None:
            msg.operator_recoveries = recoveries.snapshot()
        msg.locations = self._locations()
        msg.inventory = n.inventory.to_msgs()
        msg.equipment = n.equipment.to_msgs()
        msg.bays = n.equipment.bay_msgs()
        msg.sessions, msg.queue = n.sessions.to_msgs(), n.ops.queue_msgs()
        res = getattr(n, 'reservations', None)
        if res is not None:
            msg.zone_locks = [f'{z}={h}' for z, h in sorted(res.zone_snapshot().items())]
        evac = getattr(n, 'evac', None)
        if evac is not None:
            msg.evacuations = evac.describe()
        pairs = {}
        for r in n.robots.values():
            if r.task_id and r.role in ('leader', 'follower', 'assist_gripper', 'assist_suction'):
                pairs.setdefault(r.task_id, []).append(f'{r.id}({r.role})')
        msg.coop_pairs = [f'{t}: {" + ".join(v)}' for t, v in pairs.items()]
        caps = getattr(n, 'capabilities', None)
        if caps is not None:
            self._sense_nav_camera(caps)
            msg.capabilities = caps.to_msgs(toolbox_cleanup=supports_toolbox_cleanup(n))
            for item in retail_supply.BOTTLES:
                if retail_supply.uses_retail_pickplace(n, item):
                    why = retail_supply.request_error(n, [item])
                    msg.capabilities.append(Capability(
                        name=f'supply.{item}', enabled=why is None, reason=why or ''))
            for item, spec in n.locs['items'].items():
                if spec.get('supply_skill') == 'stock_pick':
                    why = n.stock_supply_error(item)
                    msg.capabilities.append(Capability(
                        name=f'supply.{item}', enabled=why is None, reason=why or ''))
            coop = getattr(n, 'cooperative_client', None)
            if coop is None or not coop.server_is_ready():
                for capability in msg.capabilities:
                    if capability.name == 'feature.cooperative_transport':
                        capability.enabled = False
                        capability.reason = '협동 실행기 사용 불가'
        msg.events = [EventEntry(stamp=float(e['ts']), level=e['level'], robot_id=e['robot_id'] or '',
                                 task_id=e['task_id'] or '', message=e['message'],
                                 category=e.get('category') or '') for e in list(n.events.recent)[-100:]]
        st = self._get_stats()
        if st:
            msg.tasks_done = int(st['success'] + st['failed'])
            msg.tasks_success = int(st['success'])
            msg.tasks_failed = int(st['failed'])
            msg.success_rate = float(st['success_rate'])
            msg.avg_task_sec = float(st['avg_total_sec'])
        self.pub.publish(msg)
        priorities = {
            r.id: (3 if (r.role in ('leader', 'follower') or r.control_override == 'COOPERATIVE')
                   else 2 if getattr(r, 'holding', '')
                   else 1 if (r.task_id and getattr(r, 'target', '') != r.home)
                   else 0)
            for r in n.robots.values()
        }
        self.priority_pub.publish(String(data=json.dumps(priorities)))

    def _sense_nav_camera(self, caps):
        """주행 카메라 토픽에 발행자가 보이면 nav_camera 활성으로 표시 (구독하지 않음 · 대역폭 0)."""
        seen = any(self.node.count_publishers(names.ns(rid, names.NAV_CAM_RGB)) > 0 for rid in self.node.robots)
        (caps.live_sensors.add if seen else caps.live_sensors.discard)('nav_camera')

    def _get_stats(self):
        db = getattr(self.node, 'db', None)
        if db is not None and time.monotonic() - self._stats_at > 5.0:
            try:
                self._stats = db.stats()
            except Exception:
                pass
            self._stats_at = time.monotonic()
        return self._stats

    def _locations(self):
        occupied = {}
        occupied.update(self.node.reservations.snapshot())       # 예약 = 점유 (가는 중 포함)
        blocked = getattr(self.node.reservations, 'blocked_places', dict)
        for p, eq in blocked().items():                          # 장비 동선으로 잠긴 장소 → 장비 id
            occupied.setdefault(p, eq)
        for r in self.node.robots.values():
            if r.state == RobotState.FAILED and r.location:
                occupied[r.location] = r.id                      # 고장 로봇 자리는 표시 유지
        out = []
        for name in self.node.locs['locations']:
            m = LocationState()
            m.name = name
            m.provisional = name in self.node.provisional
            m.robot_id = occupied.get(name, '')
            m.state = LocationState.OCCUPIED if m.robot_id else LocationState.EMPTY
            out.append(m)
        return out
