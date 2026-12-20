"""Front RGB-D survey, reserved Nav2 approach, and precise stock PickPlace."""
import math

from repair_common.config_loader import ConfigLoader, location_xyyaw
from repair_common.names import base_frame
from repair_common.stock_approach import offset_xy, stock_dock, stock_retreat
from repair_interfaces.msg import RobotState

from ..toolbox_pose import wait_for_pose


def _overlaps(a, b):
    return a[0] <= b[2] and a[2] >= b[0] and a[1] <= b[3] and a[3] >= b[1]


def scan_and_pick(runner, robot, item, abort):
    node = runner.node
    profiles = ConfigLoader().load('manipulation/skills.yaml')['suction_transfers']
    profile = profiles.get(robot.id, {}).get(item, {})
    source = profile.get('stock_pick', {})
    location, zone = source.get('location'), source.get('approach_zone')

    def fail(reason):
        robot.last_message = reason
        return False

    path_allowed = profile.get('arm_path_surveyed') is True or node.stock_validation
    if (getattr(node.mover, 'name', '') != 'reservations' or not path_allowed
            or not location or robot.location != location or node.reservations.snapshot().get(location) != robot.id):
        return fail('stock_approach_unavailable')
    rect = node.reservations.zones.get(zone, {}).get('rect')
    if not rect or len(rect) != 4 or not all(map(math.isfinite, rect)):
        return fail('stock_approach_corridor_unsurveyed')
    zones = {zone}
    zones.update(name for name, spec in node.reservations.zones.items()
                 if spec.get('rect') and _overlaps(rect, spec['rect']))
    holder = f'{robot.id}:manip'
    ok, reason = node.reservations.lock_zones(zones, holder, [r for r in node.robots.values() if r is not robot])
    if not ok:
        return fail(reason)
    generation = node.estop_generation
    moving = False
    lookup = lambda: node.toolbox_pose.lookup(robot.id)

    def check():
        runner._check()
        if node.estop or node.estop_generation != generation:
            abort()

    def detect(request):
        check()
        robot.arm_safe = False
        robot.state = RobotState.DETECTING
        pose = node.detector.detect(robot.id, request)
        if pose is not None:
            robot.arm_safe = True
        check()
        return pose

    try:
        scan = wait_for_pose(lookup, check)
        if scan is None:
            return fail('stock_scan_tf_unavailable')
        coarse = detect(f'{item}:scan')
        if coarse is None:
            return fail('stock_front_observation_unconfirmed')
        after_scan = wait_for_pose(lookup, check)
        scan_move_tol = max(float(profile['position_tolerance_m']), 0.09)
        scan_yaw_move_tol = max(float(profile['yaw_tolerance_rad']), 0.08)
        if (after_scan is None or math.dist(after_scan[:2], scan[:2]) > scan_move_tol
                or abs(math.remainder(after_scan[2] - scan[2], math.tau)) > scan_yaw_move_tol):
            return fail('stock_scan_base_moved')
        point = coarse.pose.position
        if coarse.header.frame_id != base_frame(robot.id) or not all(map(math.isfinite, (point.x, point.y, point.z))):
            return fail('stock_front_observation_invalid')
        center = offset_xy(*scan, point.x, point.y)
        yaw = location_xyyaw(node.locs, location)[2]
        model = ConfigLoader().load('robots/robot_models.yaml')['ur10e_mobile']
        goal = stock_dock(center, yaw, model['arm_forward_m'], profile['reach_m'])
        footprint = ConfigLoader().load('safety/navigation.yaml')['footprint_m']
        margin = max(math.hypot(*point) for point in footprint) + profile['position_tolerance_m']
        if any(not (rect[0] + margin <= p[0] <= rect[2] - margin
                    and rect[1] + margin <= p[1] <= rect[3] - margin) for p in (scan, goal, stock_retreat(goal))):
            runner.log.warn(
                f'stock_approach 밖: scan={tuple(round(v, 3) for v in scan)} '
                f'goal={tuple(round(v, 3) for v in goal)} '
                f'retreat={tuple(round(v, 3) for v in stock_retreat(goal))} '
                f'rect={rect} margin={margin:.3f}',
                robot_id=robot.id, task_id=runner.task.id,
            )
            return fail('stock_approach_outside_reserved_corridor')
        check()
        moving = True
        stage = stock_retreat(goal)
        if math.dist(scan[:2], stage[:2]) > profile['position_tolerance_m']:
            if not robot.move_to_pose(location, stage):
                return fail('stock_approach_stage_stop_unconfirmed')
            check()
        if not robot.move_to_pose(location, goal):
            return fail('stock_approach_stop_unconfirmed')
        moving = False
        arrived = wait_for_pose(lookup, check)
        dock_pos_tol = float(profile.get('dock_position_tolerance_m', profile['position_tolerance_m']))
        dock_yaw_tol = float(profile.get('dock_yaw_tolerance_rad', profile['yaw_tolerance_rad']))
        if (arrived is None or math.dist(arrived[:2], goal[:2]) > dock_pos_tol
                or abs(math.remainder(arrived[2] - goal[2], math.tau)) > dock_yaw_tol):
            return fail('stock_approach_pose_unverified')
        precise = detect(item)
        if precise is None:
            return fail('stock_top_observation_unconfirmed')
        top = precise.pose.position
        agree_tol = max(
            float(profile['observation_tolerance_m']),
            float(source.get('scan_match_tolerance_m', profile['observation_tolerance_m'])),
        )
        if (precise.header.frame_id != base_frame(robot.id) or not all(map(math.isfinite, (top.x, top.y, top.z)))
                or math.dist(center, offset_xy(*arrived, top.x, top.y)) > agree_tol):
            return fail('stock_observations_disagree')
        check()
        return robot.pick(item, precise)
    finally:
        if moving:
            robot.arm_safe = False
        if robot.arm_safe:
            node.reservations.unlock_zones(holder)
