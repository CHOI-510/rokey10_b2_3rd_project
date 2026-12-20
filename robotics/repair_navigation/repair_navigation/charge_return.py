"""Select an unambiguous charging destination and track its required waypoint."""

import math
import threading
from copy import deepcopy

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from repair_common.config_loader import load_locations, load_timing, location_xyyaw

CHARGERS = ('charge_A', 'charge_B', 'charge_C')
POSITION_MATCH_M = 0.01
YAW_MATCH_RAD = 0.01
WAYPOINT_RADIUS_M = 0.10


def charge_waypoint(target, locations=None):
    """Match coordinates conservatively; ambiguous registered poses are not charging goals."""
    locations = load_locations() if locations is None else locations
    matches = []
    for name in CHARGERS:
        x, y, yaw = location_xyyaw(locations, name)
        if (math.hypot(target.x - x, target.y - y) <= POSITION_MATCH_M
                and abs(math.remainder(target.yaw - yaw, math.tau)) <= YAW_MATCH_RAD):
            matches.append(name)
    if len(matches) != 1:
        return None
    charge = matches[0]
    for name in locations['locations']:
        if name == charge:
            continue
        x, y, _ = location_xyyaw(locations, name)
        if math.hypot(target.x - x, target.y - y) <= POSITION_MATCH_M:
            return None
    waypoint = location_xyyaw(locations, charge + '_wait')
    if not all(math.isfinite(value) for value in waypoint):
        raise RuntimeError('Charging waypoint is not finite')
    return waypoint


def route_waypoints(target, current_pose, locations):
    """Leave the lift/charger bay before crossing the shop, then align at the destination."""
    start_x, start_y = current_pose[:2]
    waypoints = []
    for name in CHARGERS:
        cx, cy, _ = location_xyyaw(locations, name)
        if math.hypot(start_x - cx, start_y - cy) <= 0.65:
            if math.hypot(target.x - cx, target.y - cy) > 0.65:
                wait = location_xyyaw(locations, name + '_wait')
                if math.hypot(target.x - wait[0], target.y - wait[1]) > POSITION_MATCH_M:
                    waypoints.append(wait)
            break
    entry = None
    for tray, corridor in locations.get('lift_route_corridors', {}).items():
        waypoint = location_xyyaw(locations, corridor['waypoint'])
        low, high = corridor['exit_x']
        exit_y = corridor['exit_y_min']
        if low <= start_x <= high and start_y > exit_y:
            if not (low <= target.x <= high and target.y > exit_y):
                if math.hypot(target.x - waypoint[0], target.y - waypoint[1]) > POSITION_MATCH_M:
                    waypoints.append((*waypoint[:2], math.remainder(waypoint[2] + math.pi, math.tau)))
        tray_x, tray_y, _ = location_xyyaw(locations, tray)
        if math.hypot(target.x - tray_x, target.y - tray_y) <= POSITION_MATCH_M:
            low, high = corridor['entry_x']
            if start_y < corridor['entry_y_min'] or not low <= start_x <= high:
                entry = waypoint
    if entry is not None:
        waypoints.append(entry)
    charge = charge_waypoint(target, locations)
    if charge is not None:
        eff_x = waypoints[-1][0] if waypoints else start_x
        if eff_x > -1.5 and charge[0] < -4.5:
            # 동쪽 구역에서 서쪽 충전소(charge_A/B) 복귀 시 충전 중인 charge_C(-3.5, -8.4) 전면을 침범하지 않도록
            # 넓은 주 통로(y=-3.4)를 따라 목표 충전소 X열까지 먼저 서진한 뒤 남하한다.
            waypoints.append((charge[0], -3.4, -math.pi / 2.0))
        waypoints.append(charge)
    return waypoints, charge is not None


class ChargeRoute:
    """Retain each remaining waypoint until feedback confirms passage in route order."""

    def __init__(self, node, waypoint, destination, behavior_tree, *, radius=WAYPOINT_RADIUS_M):
        self.node = node
        self.waypoints = []
        if waypoint:
            for x, y, yaw in ([waypoint] if isinstance(waypoint[0], (float, int)) else waypoint):
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
                self.waypoints.append(pose)
        self.destination = deepcopy(destination)
        self.behavior_tree = behavior_tree
        self.radius = radius
        freshness = load_timing().get('sensor_freshness_s', {})
        self._max_age_ns = int(
            max(
                float(freshness.get('tf_age_s', 0.35)),
                float(freshness.get('wall_age_s', 0.35)),
                1.0,
            )
            * 1_000_000_000
        )
        self._next = 0
        self._feedback_seen = 0
        self._dropped_frame = 0
        self._dropped_stamp = 0
        self._min_dist = None
        self._lock = threading.Lock()

    def feedback(self, message):
        pose = message.feedback.current_pose
        with self._lock:
            self._feedback_seen += 1
        if pose.header.frame_id != 'map':
            with self._lock:
                self._dropped_frame += 1
            return
        stamp = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec
        now = self.node.get_clock().now().nanoseconds
        if not stamp or abs(now - stamp) > self._max_age_ns:
            with self._lock:
                self._dropped_stamp += 1
            return
        p = pose.pose.position
        with self._lock:
            while self._next < len(self.waypoints):
                w = self.waypoints[self._next].pose.position
                dist = math.hypot(p.x - w.x, p.y - w.y)
                if self._min_dist is None or dist < self._min_dist:
                    self._min_dist = dist
                if dist <= self.radius:
                    self._next += 1
                else:
                    break

    def passed(self):
        with self._lock:
            ok = self._next == len(self.waypoints)
            seen = self._feedback_seen
            dropped_frame = self._dropped_frame
            dropped_stamp = self._dropped_stamp
            min_dist = self._min_dist
            idx = self._next
            total = len(self.waypoints)
        if not ok and hasattr(self.node, 'get_logger'):
            self.node.get_logger().warning(
                f'ChargeRoute not passed: {idx}/{total} radius={self.radius:.2f} '
                f'seen={seen} drop_frame={dropped_frame} drop_stamp={dropped_stamp} '
                f'min_dist={min_dist} max_age_s={self._max_age_ns / 1e9:.2f}'
            )
        return ok

    def next_pose(self):
        with self._lock:
            return deepcopy(self.waypoints[self._next] if self._next < len(self.waypoints) else self.destination)

    def goal(self):
        result = NavigateThroughPoses.Goal()
        result.behavior_tree = self.behavior_tree
        with self._lock:
            result.poses = deepcopy([*self.waypoints[self._next:], self.destination])
        stamp = self.node.get_clock().now().to_msg()
        for pose in result.poses:
            pose.header.stamp = stamp
        return result
