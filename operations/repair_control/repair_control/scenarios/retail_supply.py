"""Single-item retail supply using the fitted-top Detect and V2 PickPlace contracts."""

import math

from repair_common.config_loader import location_xyyaw
from repair_interfaces.msg import RobotState

from ..task_manager import Step
from ..toolbox_pose import wait_for_pose

BOTTLES = ('engine_oil', 'washer_fluid', 'bulb_box')    # 판매대 PickPlace 대상
RETAIL_STANDOFF_M = 1.00


def uses_retail_pickplace(node, item):
    caps = getattr(node, 'capabilities', None)
    return bool(caps and not caps.profile.startswith('fake') and item in BOTTLES)


def request_error(node, items):
    if not any(uses_retail_pickplace(node, item) for item in items):
        return None
    if len(items) != 1:
        return '판매품 PickPlace 공급은 품목 1종씩 요청해야 합니다'
    if not node.capabilities.skill_ok('retail_pick') or not node.detector.retail_top.service_is_ready():
        return 'UNSUPPORTED: 판매품 윗면 관측 및 집기 접속 미준비'
    return None


def delivery_steps(node, task, item, robot):
    source = node.locs['items'][item]['pick_from']
    return [
        Step('move', source), Step('retail_pick', item, source),
        Step('move', node.tasks.tray(task)), Step('retail_place', item, task.workplace),
        Step('home', robot.home),
    ]


def record_placement(node, task, robot, item):
    robot.holding = ''
    node.sessions.handoff(task.workplace, task.id, [item], [robot.id])


def execute_step(runner, robot, step):
    node, task = runner.node, runner.task
    location = step.arg if step.kind == 'retail_pick' else node.tasks.tray(task)
    if robot.location != location or node.reservations.snapshot().get(location) != robot.id:
        robot.last_message = 'retail_supply_reservation_unavailable'
        return False
    pose_tracker = getattr(node, 'toolbox_pose', None)
    if step.kind == 'retail_pick' and pose_tracker is not None and hasattr(robot, 'move_to_pose'):
        return _scan_approach_and_pick(runner, robot, step, location, pose_tracker)
    if not node.ops.begin(robot, step.kind, location, task.id,
                          extra_zones=('shelf_search',) if step.kind == 'retail_pick' else ()):
        robot.last_message = 'retail_supply_reservation_unavailable'
        return False
    try:
        if step.kind == 'retail_pick':
            robot.state = RobotState.DETECTING
            robot.arm_safe = False
            pose = node.detector.detect(robot.id, step.target, retail_top=True)
            if pose is None:
                robot.last_message = 'retail_top_observation_unconfirmed'
                return False
            robot.arm_safe = True
            runner._check()
            ok = robot.pick(step.target, pose, retail=True)
            if ok:
                robot.holding = step.target
            return ok
        ok = robot.place(step.target, f'retail_place:{step.arg}')
        if ok:
            record_placement(node, task, robot, step.target)
        return ok
    finally:
        node.ops.end(robot, robot.arm_safe, task.id, retain_zones_on_failure=True)


def _scan_approach_and_pick(runner, robot, step, location, pose_tracker):
    node, task = runner.node, runner.task
    holder = f'{robot.id}:manip'
    ok, reason = node.reservations.lock_zones(
        ('shelf_search',), holder, [r for r in node.robots.values() if r is not robot])
    if not ok:
        robot.last_message = reason or 'retail_supply_reservation_unavailable'
        return False
    generation = getattr(node, 'estop_generation', 0)
    lookup = lambda: pose_tracker.lookup(robot.id)
    moving = False

    def check():
        runner._check()
        if node.estop or getattr(node, 'estop_generation', 0) != generation:
            runner._check()

    try:
        if 'retail_shelf_scan' in node.locs.get('locations', {}):
            scan_station = location_xyyaw(node.locs, 'retail_shelf_scan')
            cur = wait_for_pose(lookup, check)
            if cur is None or math.hypot(cur[0] - scan_station[0], cur[1] - scan_station[1]) > 0.25:
                moving = True
                if not robot.move_to_pose(location, scan_station):
                    robot.last_message = 'retail_scan_approach_failed'
                    return False
                moving = False
        scan = wait_for_pose(lookup, check)
        if scan is None:
            robot.last_message = 'retail_scan_tf_unavailable'
            return False
        robot.state = RobotState.DETECTING
        robot.arm_safe = False
        pose = node.detector.detect(robot.id, step.target, retail_top=True)
        if pose is None:
            robot.last_message = 'retail_top_observation_unconfirmed'
            return False
        robot.arm_safe = True
        check()
        scan_x, scan_y, scan_yaw = scan
        point = pose.pose.position
        c_s, sn_s = math.cos(scan_yaw), math.sin(scan_yaw)
        world_x = scan_x + c_s * point.x - sn_s * point.y
        world_y = scan_y + sn_s * point.x + c_s * point.y
        shelf_yaw = location_xyyaw(node.locs, location)[2]
        goal = (
            world_x - RETAIL_STANDOFF_M * math.cos(shelf_yaw),
            world_y - RETAIL_STANDOFF_M * math.sin(shelf_yaw),
            shelf_yaw,
        )
        if (10.0 <= goal[0] <= 14.5 and -8.00 <= goal[1] <= -5.80
                and math.hypot(goal[0] - scan_x, goal[1] - scan_y) > 0.12):
            moving = True
            if not robot.move_to_pose(location, goal):
                robot.last_message = 'retail_approach_failed'
                return False
            moving = False
            arrived = wait_for_pose(lookup, check)
            if arrived is None:
                robot.last_message = 'retail_approach_tf_unavailable'
                return False
            px, py, yaw = arrived
            c_a, sn_a = math.cos(yaw), math.sin(yaw)
            dx, dy = world_x - px, world_y - py
            point.x, point.y = c_a * dx + sn_a * dy, -sn_a * dx + c_a * dy
            q = pose.pose.orientation
            half = 0.5 * (scan_yaw - yaw)
            q.z, q.w = (
                q.z * math.cos(half) + q.w * math.sin(half),
                q.w * math.cos(half) - q.z * math.sin(half),
            )
            check()
        if not node.ops.begin(robot, step.kind, location, task.id):
            robot.last_message = 'retail_supply_reservation_unavailable'
            return False
        try:
            ok = robot.pick(step.target, pose, retail=True)
            if ok:
                robot.holding = step.target
            return ok
        finally:
            node.ops.end(robot, robot.arm_safe, task.id, retain_zones_on_failure=True)
    finally:
        if moving:
            robot.arm_safe = False
        if robot.arm_safe:
            node.reservations.unlock_zones(holder)
