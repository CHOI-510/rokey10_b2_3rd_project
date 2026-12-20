"""Shuffle registered cleanup items resting on the requested worker tray."""
import math
from fnmatch import fnmatchcase
from functools import partial

import numpy as np
import rclpy
from isaacsim.core.prims import SingleRigidPrim
from pxr import Usd, UsdPhysics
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


def _plan(items, tray_lo, tray_hi, *, station_xy=None, max_reach_m=None):
    rng = np.random.default_rng()
    for _ in range(MAX_LAYOUT_ATTEMPTS):
        layout = []
        occupied = []
        for path, pos, quat, local_points in items:
            half_yaw = rng.uniform(-math.pi, math.pi) / 2
            # Stand toolboxes upright (world-Z yaw only, zero roll/pitch).
            orientation = np.array([math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)], dtype=float)
            rot = _quat_to_rotm(orientation)
            rotated = local_points @ rot[:2].T
            lo, hi = rotated.min(axis=0), rotated.max(axis=0)
            xy_min = tray_lo[:2] + EDGE_CLEARANCE_M - lo
            xy_max = tray_hi[:2] - EDGE_CLEARANCE_M - hi
            if np.any(xy_min > xy_max):
                break
            xy = rng.uniform(xy_min, xy_max)
            if np.linalg.norm(xy - pos[:2]) < MIN_TRANSLATION_M:
                break
            if (station_xy is not None and max_reach_m is not None
                    and math.hypot(float(xy[0]) - float(station_xy[0]), float(xy[1]) - float(station_xy[1])) > float(max_reach_m)):
                break
            lower, upper = xy + lo, xy + hi
            if any(np.all(lower < other_hi + ITEM_CLEARANCE_M)
                   and np.all(other_lo < upper + ITEM_CLEARANCE_M)
                   for other_lo, other_hi in occupied):
                break
            occupied.append((lower, upper))
            z_min_local = float((local_points @ rot[2]).min())
            new_z = float(tray_hi[2]) - z_min_local
            layout.append((path, np.array([xy[0], xy[1], new_z]), orientation))
        if len(layout) == len(items):
            return layout
    raise ValueError('no collision-free layout fits the worker tray')


def _cleanup_roots(stage, retail):
    items = load_common('locations.yaml')['items']
    toolbox_items = {item for item, spec in items.items()
                     if spec.get('cleanup_to') == 'tool_rack' and not spec.get('legacy')}
    disposed_items = {item for item, spec in items.items()
                      if spec.get('cleanup_policy') == 'worker_disposed' and not spec.get('legacy')}
    skills = load_common('manipulation/skills.yaml')['items']
    assets = load_assets()['assets']
    rack = retail['rack']
    rack_prim = stage.GetPrimAtPath(rack['root'])
    retail_names = [child.GetName() for child in rack_prim.GetChildren()] if rack_prim else []

    def collect(eligible):
        roots = {slot['prim'] for slot in toolbox_slots().values() if slot['item'] in eligible}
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

    return collect(toolbox_items), collect(disposed_items)


def _on_tray(stage, path, tray_lo, tray_hi):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsActive() or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
        return None
    api = UsdPhysics.RigidBodyAPI(prim)
    if not api.GetRigidBodyEnabledAttr().Get():
        return None
    pose = world_pose(path)
    if pose is None:
        return None
    points = _live_mesh_points_world(path)
    if points is None:
        bounds = _live_world_aabb(path)
        if bounds is None:
            return None
        lo, hi = bounds
    else:
        lo, hi = points.min(axis=0), points.max(axis=0)
    center_xy = (lo[:2] + hi[:2]) / 2
    if np.any(center_xy < tray_lo[:2]) or np.any(center_xy > tray_hi[:2]):
        return None
    if abs(lo[2] - tray_hi[2]) > SUPPORT_TOLERANCE_M:
        return None
    return prim, api, pose, points, lo, hi


def _shuffle(tray_path, retail, *, station_xy=None, max_reach_m=None):
    tray = _live_world_aabb(tray_path)
    if tray is None:
        raise ValueError('worker tray prim unavailable')
    tray_lo, tray_hi = tray
    stage = _stage()
    toolbox_roots, disposed_roots = _cleanup_roots(stage, retail)

    # 1) Worker directly disposes non-toolbox items resting on this tray.
    disposed_map = {resolve_rigid_body_path(root): root for root in disposed_roots}
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in sorted(disposed_map):
            hit = _on_tray(stage, path, tray_lo, tray_hi)
            if hit is None:
                continue
            prim, _, _, _, _, _ = hit
            try:
                body = SingleRigidPrim(path)
                body.initialize()
                body.set_linear_velocity(np.zeros(3))
                body.set_angular_velocity(np.zeros(3))
            except Exception:
                pass
            root_prim = stage.GetPrimAtPath(disposed_map[path])
            (root_prim if root_prim and root_prim.IsValid() else prim).SetActive(False)

    # 2) Only toolboxes remain on the tray and are repositioned upright at random XY/Yaw.
    items = []
    paths = {resolve_rigid_body_path(root) for root in toolbox_roots}
    for path in sorted(paths):
        hit = _on_tray(stage, path, tray_lo, tray_hi)
        if hit is None:
            continue
        _, api, pose, points, lo, hi = hit
        if (points is None or api.GetKinematicEnabledAttr().Get()
                or np.any(lo[:2] < tray_lo[:2] - 0.12) or np.any(hi[:2] > tray_hi[:2] + 0.12)):
            raise ValueError(f'item is fixed, overhangs, or has no mesh geometry: {path}')
        pos, quat = pose
        local_points = (points - pos) @ _quat_to_rotm(quat)
        items.append((path, pos, quat, local_points))

    if not items:
        return 0
    items.sort(key=lambda item: -np.prod(np.ptp(item[3][:, :2], axis=0)))
    layout = _plan(items, tray_lo, tray_hi, station_xy=station_xy, max_reach_m=max_reach_m)
    applied = []
    try:
        for (path, new_pos, new_quat), (_, pos, quat, _) in zip(layout, items):
            body = SingleRigidPrim(path)
            body.initialize()
            applied.append((body, pos, quat))
            body.set_linear_velocity(np.zeros(3))
            body.set_angular_velocity(np.zeros(3))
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
        locs = load_common('locations.yaml')
        obs = load_common('manipulation/observation_profiles.yaml')['profiles']['workbench_empty_slot']
        reach_m = max(0.75, float(obs.get('reach_m', 1.15)) - 0.05)
        for workplace, tray in self.retail['worker_tray']['tray_prim_by_workplace'].items():
            tray_loc = (locs.get('workplaces') or {}).get(workplace, {}).get('tray', '')
            st = (locs.get('locations') or {}).get(tray_loc)
            station_xy = (float(st['x']), float(st['y'])) if st else None
            name = f'{names.WORKBENCH_SHUFFLE_SERVICE}/{workplace}'
            self.node.create_service(Trigger, name, partial(self._handle, tray, station_xy, reach_m))

    def _handle(self, tray, station_xy, reach_m, _request, response):
        if not self.world.is_playing():
            response.message = 'simulation is paused'
            return response
        try:
            count = _shuffle(tray, self.retail, station_xy=station_xy, max_reach_m=reach_m)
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
