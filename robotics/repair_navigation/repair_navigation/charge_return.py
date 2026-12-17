"""Select an unambiguous charging destination and track its required waypoint."""

import math
import threading
from copy import deepcopy

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from repair_common.config_loader import load_locations, location_xyyaw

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
    """Leave the lift corridor before crossing the shop, then align at the destination."""
    start_x, start_y = current_pose[:2]
    waypoints = []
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
        waypoints.append(charge)
    return waypoints, charge is not None


class ChargeRoute:
    """Retain each remaining waypoint until feedback confirms passage in route order."""

    def __init__(self, node, waypoint, destination, behavior_tree, *, radius=WAYPOINT_RADIUS_M):
        self.node = node
        self.waypoints = []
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
        self._next = 0
        self._lock = threading.Lock()

    def feedback(self, message):
        pose = message.feedback.current_pose
        if pose.header.frame_id != 'map':
            return
        stamp = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec
        now = self.node.get_clock().now().nanoseconds
        if not stamp or abs(now - stamp) > 350_000_000:
            return
        p = pose.pose.position
        with self._lock:
            if self._next < len(self.waypoints):
                w = self.waypoints[self._next].pose.position
                if math.hypot(p.x - w.x, p.y - w.y) <= self.radius:
                    self._next += 1

    def passed(self):
        with self._lock:
            return self._next == len(self.waypoints)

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
