"""Shuffle existing loose rigid bodies on the requested worker tray."""
import math
from functools import partial

import numpy as np
import rclpy
from isaacsim.core.prims import SingleRigidPrim
from pxr import UsdPhysics
from std_srvs.srv import Trigger

from arm_link import _live_world_aabb, _stage, q_mul, world_pose
from retail_grasp.retail_plan import load_config
from shop_config import names


EDGE_CLEARANCE_M = 0.01
ITEM_CLEARANCE_M = 0.01
SUPPORT_TOLERANCE_M = 0.03
MIN_TRANSLATION_M = 0.01
MAX_LAYOUT_ATTEMPTS = 128


def _plan(items, tray_lo, tray_hi):
    rng = np.random.default_rng()
    for _ in range(MAX_LAYOUT_ATTEMPTS):
        layout = []
        occupied = []
        for body, pos, quat, corners in items:
            yaw = rng.uniform(-math.pi, math.pi)
            c, s = math.cos(yaw), math.sin(yaw)
            rotated = corners @ np.array([[c, s], [-s, c]])
            lo, hi = rotated.min(axis=0), rotated.max(axis=0)
            xy_min = tray_lo[:2] + EDGE_CLEARANCE_M - lo
            xy_max = tray_hi[:2] - EDGE_CLEARANCE_M - hi
            if np.any(xy_min > xy_max):
                break
            xy = rng.uniform(xy_min, xy_max)
            if np.linalg.norm(xy - pos[:2]) < MIN_TRANSLATION_M:
                break
            lower, upper = xy + lo, xy + hi
            if any(np.all(lower < other_hi + ITEM_CLEARANCE_M)
                   and np.all(other_lo < upper + ITEM_CLEARANCE_M)
                   for other_lo, other_hi in occupied):
                break
            occupied.append((lower, upper))
            yaw_delta = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
            layout.append((body, np.array([*xy, pos[2]]), q_mul(yaw_delta, quat)))
        if len(layout) == len(items):
            return layout
    raise ValueError('no collision-free layout fits the worker tray')


def _shuffle(tray_path):
    tray = _live_world_aabb(tray_path)
    if tray is None:
        raise ValueError('worker tray prim unavailable')
    tray_lo, tray_hi = tray
    items = []
    stage = _stage()
    tray_root = stage.GetPrimAtPath(tray_path).GetPath().GetParentPath()
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        path = prim.GetPath()
        if path.HasPrefix(tray_root):
            continue
        api = UsdPhysics.RigidBodyAPI(prim)
        if not api.GetRigidBodyEnabledAttr().Get():
            continue
        pose = world_pose(str(path))
        if pose is None:
            continue
        pos, quat = pose
        # The pivot can differ from the center of the footprint.
        if np.any(pos[:2] < tray_lo[:2]) or np.any(pos[:2] > tray_hi[:2]):
            continue
        bounds = _live_world_aabb(str(path))
        if bounds is None:
            continue
        lo, hi = bounds
        if abs(lo[2] - tray_hi[2]) > SUPPORT_TOLERANCE_M:
            continue
        if (api.GetKinematicEnabledAttr().Get()
                or np.any(lo[:2] < tray_lo[:2]) or np.any(hi[:2] > tray_hi[:2])):
            raise ValueError(f'item is fixed or overhangs the worker tray: {path}')
        body = SingleRigidPrim(str(path))
        body.initialize()
        corners = np.array([[x, y] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])])
        items.append((body, pos, quat, corners - pos[:2]))

    items.sort(key=lambda item: -np.prod(np.ptp(item[3], axis=0)))
    layout = _plan(items, tray_lo, tray_hi)
    applied = []
    try:
        for (body, new_pos, new_quat), (_, pos, quat, _) in zip(layout, items):
            applied.append((body, pos, quat))
            body.set_world_pose(position=new_pos, orientation=new_quat)
    except Exception:
        for body, pos, quat in reversed(applied):
            body.set_world_pose(position=pos, orientation=quat)
        raise
    return len(layout)


class WorkbenchShuffle:
    def __init__(self, world):
        self.world = world
        self.node = rclpy.create_node('isaac_workbench_shuffle')
        for workplace, tray in load_config()['worker_tray']['tray_prim_by_workplace'].items():
            name = f'{names.WORKBENCH_SHUFFLE_SERVICE}/{workplace}'
            self.node.create_service(Trigger, name, partial(self._handle, tray))

    def _handle(self, tray, _request, response):
        if not self.world.is_playing():
            response.message = 'simulation is paused'
            return response
        try:
            count = _shuffle(tray)
        except (ValueError, RuntimeError) as exc:
            response.message = str(exc)
            return response
        response.success = True
        response.message = f'{count} items repositioned'
        return response

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def close(self):
        self.node.destroy_node()
