"""Select charging and Lift 1/2 corridor avoidance waypoints and track sequential passage."""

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
CORRIDOR_WAYPOINT_RADIUS_M = 0.75

WEST_CORRIDOR_X = -5.80
CORRIDOR_Y = -0.02

TOOL_RACKS = ('tool_rack', 'tool_rack_2')
TOOL_RACK_NEAR_M = 0.75
TOOL_RACK_BACKOUT_M = 1.10
TOOL_RACK_BACKOUT_RADIUS_M = 0.30


def _upper_pocket(x: float, y: float):
    """Classify upper-shop pockets (y > 0.55) separated by Lift 1 [-3.5, -0.2] and Lift 2 [7.2, 10.8]."""
    if y <= 0.55:
        return None
    if x < -3.6:
        return 'west'
    if 0.2 <= x <= 7.1:
        return 'lift_1'
    if 10.9 <= x <= 15.2:
        return 'lift_2'
    if x > 15.2:
        return 'waste'
    return None


def _portal_xy(locations: dict, pocket: str):
    if pocket == 'lift_1':
        x, y, _ = location_xyyaw(locations, 'lift_1_wait')
        return x, y
    if pocket == 'lift_2':
        x, y, _ = location_xyyaw(locations, 'lift_2_wait')
        return x, y
    if pocket == 'waste':
        x, _, _ = location_xyyaw(locations, 'waste_wait')
        return x, CORRIDOR_Y
    return WEST_CORRIDOR_X, CORRIDOR_Y


def _in_entry_lane(pocket: str, cur_x: float, cur_y: float) -> bool:
    if pocket == 'lift_1':
        return cur_y >= -0.25 and 0.4 <= cur_x <= 2.6
    if pocket == 'lift_2':
        return cur_y >= -0.25 and 11.5 <= cur_x <= 13.7
    if pocket == 'waste':
        return cur_y >= -0.25 and cur_x >= 15.4
    if pocket == 'west':
        return cur_y >= -0.25 and cur_x <= -4.4
    return False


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


def tool_rack_backout(locations, cur_x, cur_y, target):
    """Waypoint straight back from a tool rack stop, or None when the robot is not leaving one.

    The robot stands about 1 m from the rack, facing it. Sent straight to a goal beside the rack it
    turns and advances together, which swings its front corner toward the table until the LiDAR
    Stop polygon holds it there for good.
    """
    for name in TOOL_RACKS:
        if name not in locations['locations']:
            continue
        x, y, yaw = location_xyyaw(locations, name)
        if math.hypot(cur_x - x, cur_y - y) > TOOL_RACK_NEAR_M:
            continue
        if math.hypot(target.x - x, target.y - y) <= TOOL_RACK_NEAR_M:
            return None
        return (cur_x - TOOL_RACK_BACKOUT_M * math.cos(yaw), cur_y - TOOL_RACK_BACKOUT_M * math.sin(yaw),
                yaw, TOOL_RACK_BACKOUT_RADIUS_M)
    return None


def plan_route_waypoints(target, current_xy=None):
    """Build ordered [(x, y, yaw, radius_m), ...] waypoints avoiding Lift 1/2 bays and aligning chargers.

    Returns (waypoints, is_charge_route). Empty waypoints means direct NavigateToPose is safe.
    """
    locations = load_locations()
    waypoints = []
    dest_pocket = _upper_pocket(target.x, target.y)
    start_pocket = None
    if current_xy is not None and all(math.isfinite(v) for v in current_xy[:2]):
        cur_x, cur_y = float(current_xy[0]), float(current_xy[1])
        backout = tool_rack_backout(locations, cur_x, cur_y, target)
        if backout is not None:
            waypoints.append(backout)
        start_pocket = _upper_pocket(cur_x, cur_y)
        if start_pocket is not None and start_pocket != dest_pocket:
            px, py = _portal_xy(locations, start_pocket)
            if (math.hypot(cur_x - px, cur_y - py) > CORRIDOR_WAYPOINT_RADIUS_M
                    and math.hypot(target.x - px, target.y - py) > CORRIDOR_WAYPOINT_RADIUS_M):
                waypoints.append((px, py, -math.pi / 2.0, CORRIDOR_WAYPOINT_RADIUS_M))

    if dest_pocket is not None and current_xy is not None and all(math.isfinite(v) for v in current_xy[:2]):
        already_aligned = (
            start_pocket == dest_pocket
            or _in_entry_lane(dest_pocket, float(current_xy[0]), float(current_xy[1]))
        )
        if not already_aligned:
            px, py = _portal_xy(locations, dest_pocket)
            if math.hypot(target.x - px, target.y - py) > CORRIDOR_WAYPOINT_RADIUS_M:
                entry = (px, py, math.pi / 2.0, CORRIDOR_WAYPOINT_RADIUS_M)
                if not waypoints or math.hypot(waypoints[-1][0] - px, waypoints[-1][1] - py) > 0.05:
                    waypoints.append(entry)

    charger_wp = charge_waypoint(target)
    if charger_wp is not None:
        waypoints.append((charger_wp[0], charger_wp[1], charger_wp[2], WAYPOINT_RADIUS_M))
    return waypoints, charger_wp is not None


def _make_pose(x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return pose


class ChargeRoute:
    """Never remove a required waypoint from a retry without observing the robot there."""

    def __init__(self, node, waypoints, destination, behavior_tree, *, requires_final_settle=True):
        self.node = node
        if waypoints and isinstance(waypoints[0], (int, float)):
            entries = [(waypoints[0], waypoints[1], waypoints[2],
                        waypoints[3] if len(waypoints) > 3 else WAYPOINT_RADIUS_M)]
        else:
            entries = [
                (wp[0], wp[1], wp[2], wp[3] if len(wp) > 3 else WAYPOINT_RADIUS_M)
                for wp in waypoints
            ]
        if not entries:
            raise ValueError('ChargeRoute requires at least one waypoint')
        self.waypoints = [_make_pose(x, y, yaw) for x, y, yaw, _ in entries]
        self.radii = [float(r) for _, _, _, r in entries]
        self.waypoint = self.waypoints[0]
        self.destination = deepcopy(destination)
        self.behavior_tree = behavior_tree
        self.requires_final_settle = requires_final_settle
        self._passed_count = 0
        self._lock = threading.Lock()

    def mark_if_near(self, x: float, y: float):
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        with self._lock:
            while self._passed_count < len(self.waypoints):
                w = self.waypoints[self._passed_count].pose.position
                if math.hypot(x - w.x, y - w.y) <= self.radii[self._passed_count]:
                    self._passed_count += 1
                else:
                    break

    def feedback(self, message):
        pose = message.feedback.current_pose
        if pose.header.frame_id != 'map':
            return
        stamp = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec
        now = self.node.get_clock().now().nanoseconds
        if not stamp or abs(now - stamp) > 350_000_000:
            return
        p = pose.pose.position
        self.mark_if_near(p.x, p.y)

    def passed(self):
        with self._lock:
            return self._passed_count >= len(self.waypoints)

    def next_pose(self):
        with self._lock:
            if self._passed_count >= len(self.waypoints):
                return deepcopy(self.destination)
            return deepcopy(self.waypoints[self._passed_count])

    def goal(self):
        result = NavigateThroughPoses.Goal()
        result.behavior_tree = self.behavior_tree
        with self._lock:
            remaining = [deepcopy(wp) for wp in self.waypoints[self._passed_count:]]
        result.poses = [*remaining, deepcopy(self.destination)]
        stamp = self.node.get_clock().now().to_msg()
        for pose in result.poses:
            pose.header.stamp = stamp
        return result
