"""PR #106 direct Mecanum approach for standalone and reserved simulator operations."""
from contextlib import contextmanager
import math

import numpy as np

from arm_link import _quat_to_rotm, world_pose
from coop.leader_follower_ctrl import MecanumFormationDriver, RIDGEBACK_WHEEL_NAMES


def approach_frames(motion, base_path, goal, sim_time, *, check_scan=None, v_max=0.25, pos_tol_m=0.04, monitor_settle=False):
    """Yield one physics frame at a time and return arrival and residual errors.

    The caller must own the wheels exclusively and confirm the arm is stowed.
    The caller steps physics after each yield and closes the generator on cancel.
    """
    if len(goal) != 3 or not all(map(math.isfinite, goal)):
        raise ValueError('approach goal must be finite world x, y, yaw')
    names = list(motion.robot.dof_names)
    wheels = np.array([names.index(w) for w in RIDGEBACK_WHEEL_NAMES], np.int32)
    driver = MecanumFormationDriver(goal[:2], goal[2], v_max=v_max, w_max=0.35, pos_tol_m=pos_tol_m)
    start = sim_time()
    arrived, dist, dyaw = False, math.inf, math.inf
    try:
        while sim_time() - start < 90:
            bp, bq = world_pose(base_path)
            rot = _quat_to_rotm(bq)
            if check_scan is not None:
                check_scan(bp, rot)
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
            if monitor_settle:
                bp, bq = world_pose(base_path)
                check_scan(bp, _quat_to_rotm(bq))
            yield
    return arrived, dist, dyaw


@contextmanager
def exclusive_actuation(stage, graph_path):
    """Suspend the authored wheel writer while keeping scan, odometry and TF live."""
    import omni.graph.core as og

    path = f'{graph_path}/Actuation.inputs:execIn'
    destination = stage.GetAttributeAtPath(path)
    source_paths = destination.GetConnections() if destination else []
    if len(source_paths) != 1:
        raise RuntimeError('toolbox_actuation_connection_unverifiable')
    source = og.Controller.attribute(str(source_paths[0]))
    target = og.Controller.attribute(path)
    if not source.is_valid() or not target.is_valid():
        raise RuntimeError('toolbox_actuation_connection_unverifiable')
    og.Controller.disconnect(source, target, update_usd=False, undoable=False)
    try:
        yield
    finally:
        og.Controller.connect(source, target, update_usd=False, undoable=False)
