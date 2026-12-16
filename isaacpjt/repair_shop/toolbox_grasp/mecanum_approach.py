"""PR #106 direct Mecanum approach for the isolated standalone simulator."""
import math

import numpy as np

from arm_link import _quat_to_rotm, world_pose
from coop.leader_follower_ctrl import MecanumFormationDriver, RIDGEBACK_WHEEL_NAMES


def approach_frames(motion, base_path, goal, sim_time):
    """Yield one physics frame at a time and return arrival and residual errors.

    The caller must own the wheels exclusively and confirm the arm is stowed.
    The caller steps physics after each yield and closes the generator on cancel.
    """
    if len(goal) != 3 or not all(map(math.isfinite, goal)):
        raise ValueError('approach goal must be finite world x, y, yaw')
    names = list(motion.robot.dof_names)
    wheels = np.array([names.index(w) for w in RIDGEBACK_WHEEL_NAMES], np.int32)
    driver = MecanumFormationDriver(goal[:2], goal[2], v_max=0.25, w_max=0.35, pos_tol_m=0.04)
    start = sim_time()
    arrived, dist, dyaw = False, math.inf, math.inf
    try:
        while sim_time() - start < 90:
            bp, bq = world_pose(base_path)
            rot = _quat_to_rotm(bq)
            heading = math.atan2(rot[1, 0], rot[0, 0])
            rates, arrived, dist, dyaw = driver.compute(np.asarray(bp[:2]), heading)
            motion.robot.set_dof_velocity_targets(rates, dof_indices=wheels)
            if arrived:
                break
            yield
    finally:
        motion.robot.set_dof_velocity_targets(np.zeros(4), dof_indices=wheels)
    if arrived:
        for _ in range(120):
            yield
    return arrived, dist, dyaw
