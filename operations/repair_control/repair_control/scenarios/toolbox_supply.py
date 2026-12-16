"""Surveyed scan followed by a reserved approach for toolbox supply."""
import math

from repair_interfaces.msg import RobotState
from repair_common.config_loader import ConfigLoader

from ..toolbox_pose import wait_for_pose


def scan_and_pick(runner, robot, item, approach, check_estop):
    """Use the surveyed scan view, then the existing reserved pickup location."""
    robot.state = RobotState.DETECTING
    generation = getattr(runner.node, 'estop_generation', 0)
    lookup = lambda: runner.node.toolbox_pose.lookup(robot.id)

    def check():
        runner._check()
        if runner.node.estop or getattr(runner.node, 'estop_generation', 0) != generation:
            check_estop()

    scan = wait_for_pose(lookup, check)
    if scan is None:
        runner.log.warn('TOOLBOX_SCAN: current map → base_link TF unavailable', robot_id=robot.id)
        return False
    scan_x, scan_y, scan_yaw = scan
    robot.arm_safe = False
    pose = runner.node.detector.detect(robot.id, item, timeout=70.0)
    if pose is None:
        runner.log.warn('TOOLBOX_DETECT: result or arm stow unconfirmed', robot_id=robot.id)
        return False
    robot.arm_safe = True  # Toolbox Detect succeeds only after the matching stow acknowledgment.
    check()
    # PR #106 standoff goal. Navigation stays on the configured, reservable pickup place.
    point = pose.pose.position
    c, sn = math.cos(scan_yaw), math.sin(scan_yaw)
    world_x = scan_x + c * point.x - sn * point.y
    world_y = scan_y + sn * point.x + c * point.y
    standoff = ConfigLoader().load('manipulation/observation_profiles.yaml')['profiles']['toolbox_front']['approach_standoff_m']
    runner.log.info(f'TOOLBOX_APPROACH {item} nominal=({world_x - standoff * c:.3f}, '
                  f'{world_y - standoff * sn:.3f}) reserved={approach}', robot_id=robot.id)
    if not runner.node.mover.go(robot, approach, check):
        runner.log.warn(f'TOOLBOX_APPROACH failed: {approach}', robot_id=robot.id)
        return False
    arrived = wait_for_pose(lookup, check)
    if arrived is None:
        runner.log.warn('TOOLBOX_APPROACH: current map → base_link TF unavailable', robot_id=robot.id)
        return False
    px, py, yaw = arrived
    c, sn = math.cos(yaw), math.sin(yaw)
    dx, dy = world_x - px, world_y - py
    point.x, point.y = c * dx + sn * dy, -sn * dx + c * dy
    q = pose.pose.orientation
    half = 0.5 * (scan_yaw - yaw)
    q.z, q.w = q.z * math.cos(half) + q.w * math.sin(half), q.w * math.cos(half) - q.z * math.sin(half)
    runner.log.info(f'TOOLBOX_APPROACH arrived: {approach}', robot_id=robot.id)
    check()
    return robot.pick(item, pose)
