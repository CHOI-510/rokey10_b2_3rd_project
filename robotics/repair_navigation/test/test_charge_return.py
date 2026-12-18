"""Verify charger return waypoints (#143) and Lift 1/2 bay avoidance corridor portals."""

import math
from types import SimpleNamespace as NS

from geometry_msgs.msg import PoseStamped
from repair_common.config_loader import load_locations, location_xyyaw
from repair_navigation.charge_return import (
    CORRIDOR_WAYPOINT_RADIUS_M,
    WAYPOINT_RADIUS_M,
    ChargeRoute,
    TOOL_RACK_BACKOUT_M,
    TOOL_RACK_BACKOUT_RADIUS_M,
    charge_waypoint,
    plan_route_waypoints,
)

LIFT_1_BAY = (-3.5, 0.8, -0.2, 5.5)
LIFT_2_BAY = (7.2, 0.8, 10.8, 5.5)


def _target(loc_name: str):
    locs = load_locations()
    x, y, yaw = location_xyyaw(locs, loc_name)
    return NS(x=x, y=y, yaw=yaw)


def _segment_enters_rect(p1, p2, rect) -> bool:
    for step in range(101):
        t = step / 100.0
        x = p1[0] + t * (p2[0] - p1[0])
        y = p1[1] + t * (p2[1] - p1[1])
        if rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]:
            return True
    return False


def test_charge_waypoint_matches_chargers_only():
    locs = load_locations()
    for charger in ('charge_A', 'charge_B', 'charge_C'):
        wp = charge_waypoint(_target(charger))
        expected = location_xyyaw(locs, f'{charger}_wait')
        assert wp == expected
    assert charge_waypoint(_target('lift_1_tray')) is None
    assert charge_waypoint(_target('stock')) is None


def test_lift_entry_and_exit_insert_corridor_waypoints():
    locs = load_locations()
    stock = location_xyyaw(locs, 'stock')[:2]
    l1_wait = location_xyyaw(locs, 'lift_1_wait')[:2]
    l2_wait = location_xyyaw(locs, 'lift_2_wait')[:2]

    # Stock -> lift_2_tray inserts lift_2_wait
    wps, is_charge = plan_route_waypoints(_target('lift_2_tray'), stock)
    assert not is_charge
    assert len(wps) == 1
    assert math.hypot(wps[0][0] - l2_wait[0], wps[0][1] - l2_wait[1]) < 1e-6
    assert wps[0][3] == CORRIDOR_WAYPOINT_RADIUS_M

    # lift_1_tray -> lift_2_tray inserts lift_1 exit AND lift_2 entry
    l1_tray = location_xyyaw(locs, 'lift_1_tray')[:2]
    wps, is_charge = plan_route_waypoints(_target('lift_2_tray'), l1_tray)
    assert not is_charge
    assert len(wps) == 2
    assert math.hypot(wps[0][0] - l1_wait[0], wps[0][1] - l1_wait[1]) < 1e-6
    assert math.hypot(wps[1][0] - l2_wait[0], wps[1][1] - l2_wait[1]) < 1e-6

    # lift_2_tray -> charge_C chains lift_2 exit + charge_C_wait
    l2_tray = location_xyyaw(locs, 'lift_2_tray')[:2]
    c_wait = location_xyyaw(locs, 'charge_C_wait')[:2]
    wps, is_charge = plan_route_waypoints(_target('charge_C'), l2_tray)
    assert is_charge
    assert len(wps) == 2
    assert math.hypot(wps[0][0] - l2_wait[0], wps[0][1] - l2_wait[1]) < 1e-6
    assert wps[0][3] == CORRIDOR_WAYPOINT_RADIUS_M
    assert math.hypot(wps[1][0] - c_wait[0], wps[1][1] - c_wait[1]) < 1e-6
    assert wps[1][3] == WAYPOINT_RADIUS_M

    # Already waiting at lift_1_wait -> lift_1_tray needs no redundant waypoint
    wps, is_charge = plan_route_waypoints(_target('lift_1_tray'), l1_wait)
    assert not is_charge and wps == []


def test_planned_routes_never_cross_lift_1_or_lift_2_bays():
    locs = load_locations()['locations']
    operational = (
        'stock', 'stock_wait', 'toolbox_scan', 'tool_rack', 'tool_rack_2',
        'retail_shelf', 'retail_shelf_wait', 'lift_1_tray', 'lift_1_wait',
        'lift_2_tray', 'lift_2_wait', 'bumper_rack_park_1', 'bumper_rack_park_2',
        'waste', 'waste_wait', 'charge_A', 'charge_B', 'charge_C',
        'refuge_west', 'refuge_east',
    )
    for src_name in operational:
        sx, sy = locs[src_name]['x'], locs[src_name]['y']
        for dst_name in operational:
            if src_name == dst_name:
                continue
            target = _target(dst_name)
            wps, _ = plan_route_waypoints(target, (sx, sy))
            chain = [(sx, sy), *((w[0], w[1]) for w in wps), (target.x, target.y)]
            for a, b in zip(chain, chain[1:]):
                assert not _segment_enters_rect(a, b, LIFT_1_BAY), f'{src_name} -> {dst_name} crossed Lift 1: {chain}'
                assert not _segment_enters_rect(a, b, LIFT_2_BAY), f'{src_name} -> {dst_name} crossed Lift 2: {chain}'


def test_leaving_a_tool_rack_backs_straight_out_first():
    locs = load_locations()
    rack_x, rack_y, rack_yaw = location_xyyaw(locs, 'tool_rack')
    # Where the robot stands after the close toolbox approach, offset from the registered stop.
    for start in ((rack_x, rack_y), (rack_x - 0.44, rack_y - 0.21)):
        for destination in ('charge_A', 'lift_1_tray', 'tool_rack_2'):
            wps, _ = plan_route_waypoints(_target(destination), start)
            x, y, yaw, radius = wps[0]
            assert (x, yaw, radius) == (start[0], rack_yaw, TOOL_RACK_BACKOUT_RADIUS_M)
            assert math.isclose(y, start[1] + TOOL_RACK_BACKOUT_M)      # the rack is at -y, so back is +y


def test_no_backout_away_from_a_tool_rack_or_for_a_goal_at_the_same_rack():
    locs = load_locations()
    rack = location_xyyaw(locs, 'tool_rack')[:2]
    scan = location_xyyaw(locs, 'toolbox_scan')[:2]
    wps, _ = plan_route_waypoints(_target('tool_rack'), rack)
    assert wps == []
    wps, _ = plan_route_waypoints(_target('tool_rack'), scan)
    assert wps == []


def test_charge_route_tracks_sequential_multi_waypoint_passage():
    clock = NS(now=lambda: NS(nanoseconds=1_000_000_000, to_msg=lambda: PoseStamped().header.stamp))
    node = NS(get_clock=lambda: clock)
    dest = PoseStamped()
    dest.header.frame_id = 'map'
    dest.pose.position.x, dest.pose.position.y = -3.5, -8.4
    route = ChargeRoute(
        node,
        [(12.687, -0.02, -1.571, 0.25), (-3.5, -6.8, 1.571, 0.10)],
        dest,
        '/tmp/charge_return.xml',
    )
    assert len(route.goal().poses) == 3
    assert not route.passed()

    def fb(x, y):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp.sec = 1
        p.pose.position.x, p.pose.position.y = x, y
        return NS(feedback=NS(current_pose=p))

    # Passing first corridor waypoint within 0.20 m leaves charger waypoint + destination
    route.feedback(fb(12.60, 0.10))
    assert not route.passed()
    assert len(route.goal().poses) == 2

    # Charger waypoint requires <= 0.10 m (0.18 m is not enough)
    route.feedback(fb(-3.5, -6.62))
    assert not route.passed()

    # Within 0.08 m of charger waypoint completes all required waypoints
    route.feedback(fb(-3.5, -6.74))
    assert route.passed()
    assert len(route.goal().poses) == 1
