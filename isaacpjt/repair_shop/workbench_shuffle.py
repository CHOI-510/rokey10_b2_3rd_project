"""Shuffle registered cleanup items resting on the requested worker tray."""
import math
from fnmatch import fnmatchcase
from functools import partial

import numpy as np
import rclpy
from isaacsim.core.prims import SingleRigidPrim
from pxr import UsdPhysics
from std_srvs.srv import Trigger

from arm_link import (_live_mesh_points_world, _live_world_aabb, _quat_to_rotm, _stage,
                      q_mul, resolve_rigid_body_path, world_pose)
from retail_grasp.retail_plan import find_item_prims, load_config
from shop_config import load_assets, load_common, names, toolbox_slots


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
        for path, pos, quat, local_points in items:
            half_yaw = rng.uniform(-math.pi, math.pi) / 2
            yaw_delta = (math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw))
            # World-Z rotation changes yaw while preserving roll and pitch.
            orientation = q_mul(yaw_delta, quat)
            rotated = local_points @ _quat_to_rotm(orientation)[:2].T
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
            layout.append((path, np.array([*xy, pos[2]]), orientation))
        if len(layout) == len(items):
            return layout
    raise ValueError('no collision-free layout fits the worker tray')


def _cleanup_roots(stage, retail):
    items = load_common('locations.yaml')['items']
    eligible = {item for item, spec in items.items()
                if spec.get('cleanup_to') and not spec.get('legacy')}
    roots = {slot['prim'] for slot in toolbox_slots().values() if slot['item'] in eligible}
    skills = load_common('manipulation/skills.yaml')['items']
    assets = load_assets()['assets']
    rack = retail['rack']
    rack_prim = stage.GetPrimAtPath(rack['root'])
    retail_names = [child.GetName() for child in rack_prim.GetChildren()] if rack_prim else []
    for item in eligible:
        spec = skills.get(item, {})
        if spec.get('prim'):
            roots.add(spec['prim'])
        roots.update((spec.get('prim_by_robot') or {}).values())
        if item in rack['item_prims']:
            roots.update(f"{rack['root']}/{name}" for name in find_item_prims(retail_names, item, retail))
        elif pattern := assets.get(item, {}).get('scene_prim'):
            parent, name_pattern = pattern.rsplit('/', 1)
            prim = stage.GetPrimAtPath(parent)
            if prim:
                roots.update(str(child.GetPath()) for child in prim.GetChildren()
                             if fnmatchcase(child.GetName(), name_pattern))
    return roots


def _shuffle(tray_path, retail):
    tray = _live_world_aabb(tray_path)
    if tray is None:
        raise ValueError('worker tray prim unavailable')
    tray_lo, tray_hi = tray
    items = []
    stage = _stage()
    paths = {resolve_rigid_body_path(root) for root in _cleanup_roots(stage, retail)}
    for path in sorted(paths):
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsActive() or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        api = UsdPhysics.RigidBodyAPI(prim)
        if not api.GetRigidBodyEnabledAttr().Get():
            continue
        pose = world_pose(path)
        if pose is None:
            continue
        points = _live_mesh_points_world(path)
        if points is None:
            # Without vertices we cannot size a rotated footprint safely.
            bounds = _live_world_aabb(path)
            if bounds is None:
                continue
            lo, hi = bounds
        else:
            lo, hi = points.min(axis=0), points.max(axis=0)
        center_xy = (lo[:2] + hi[:2]) / 2
        if np.any(center_xy < tray_lo[:2]) or np.any(center_xy > tray_hi[:2]):
            continue
        if abs(lo[2] - tray_hi[2]) > SUPPORT_TOLERANCE_M:
            continue
        if (points is None or api.GetKinematicEnabledAttr().Get()
                or np.any(lo[:2] < tray_lo[:2]) or np.any(hi[:2] > tray_hi[:2])):
            raise ValueError(f'item is fixed, overhangs, or has no mesh geometry: {path}')
        pos, quat = pose
        local_points = (points - pos) @ _quat_to_rotm(quat)
        items.append((path, pos, quat, local_points))

    items.sort(key=lambda item: -np.prod(np.ptp(item[3][:, :2], axis=0)))
    layout = _plan(items, tray_lo, tray_hi)
    applied = []
    try:
        for (path, new_pos, new_quat), (_, pos, quat, _) in zip(layout, items):
            body = SingleRigidPrim(path)
            body.initialize()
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
        self.retail = load_config()
        for workplace, tray in self.retail['worker_tray']['tray_prim_by_workplace'].items():
            name = f'{names.WORKBENCH_SHUFFLE_SERVICE}/{workplace}'
            self.node.create_service(Trigger, name, partial(self._handle, tray))

    def _handle(self, tray, _request, response):
        if not self.world.is_playing():
            response.message = 'simulation is paused'
            return response
        try:
            count = _shuffle(tray, self.retail)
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
