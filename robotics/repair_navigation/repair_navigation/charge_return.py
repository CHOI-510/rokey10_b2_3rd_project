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


def charge_waypoint(target):
    """Match coordinates conservatively; ambiguous registered poses are not charging goals."""
    locations = load_locations()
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


class ChargeRoute:
    """Never remove the waypoint from a retry without observing the robot there."""

    def __init__(self, node, waypoint, destination, behavior_tree):
        self.node = node
        self.waypoint = PoseStamped()
        self.waypoint.header.frame_id = 'map'
        self.waypoint.pose.position.x, self.waypoint.pose.position.y = waypoint[:2]
        self.waypoint.pose.orientation.z = math.sin(waypoint[2] / 2)
        self.waypoint.pose.orientation.w = math.cos(waypoint[2] / 2)
        self.destination = deepcopy(destination)
        self.behavior_tree = behavior_tree
        self._passed = False
        self._lock = threading.Lock()

    def feedback(self, message):
        pose = message.feedback.current_pose
        if pose.header.frame_id != 'map':
            return
        stamp = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec
        now = self.node.get_clock().now().nanoseconds
        if not stamp or abs(now - stamp) > 350_000_000:
            return
        p, w = pose.pose.position, self.waypoint.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y) and math.hypot(p.x - w.x, p.y - w.y) <= WAYPOINT_RADIUS_M:
            with self._lock:
                self._passed = True

    def passed(self):
        with self._lock:
            return self._passed

    def next_pose(self):
        return deepcopy(self.destination if self.passed() else self.waypoint)

    def goal(self):
        result = NavigateThroughPoses.Goal()
        result.behavior_tree = self.behavior_tree
        result.poses = ([deepcopy(self.destination)] if self.passed()
                        else [deepcopy(self.waypoint), deepcopy(self.destination)])
        stamp = self.node.get_clock().now().to_msg()
        for pose in result.poses:
            pose.header.stamp = stamp
        return result
