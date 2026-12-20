"""Pocket suction PickPlace using the #79 tray geometry and the operating arm bridge."""

import math
from functools import partial

import numpy as np

from arm_link import ArmTask, _live_world_aabb, _quat_to_rotm, _rotm_to_quat, _stage, world_pose, yaw_quat
from shop_config import _load_module, load_common, location, robot_model, size_m
from suction.cv_box_geometry import detect_horizontal_box
from suction.grip_state import SuctionCommand, is_attached, is_released, read_attachment
from suction.multi_box_plan import (
    BOX, CLEARANCE, TRAY_Y, WORKER_TRAY_GAP, plan_compaction, plan_worker_tray_slots,
)
from suction.multibox_workflow import gap_moves
from suction.transfer_geometry import (
    R_DOWN, arc_parameters, arc_point, camera_tcp_target, compaction_push_y, contact_detected,
    min_jerk, pocket_approach, shelf_clearance, tray_swing, wrist_quarter_turn,
)
from suction.tray_scan import check_tray_visibility, scan_tray


from repair_common.stock_approach import suction_fits_trip

_stock_geometry = _load_module('stock_approach')
_STOCK_TOP_CLEAR_Q = np.deg2rad([0.0, -110.0, 85.0, -65.0, -90.0, 0.0])
_WORKER_TRAY_CLEAR_Q = np.deg2rad([0.0, -115.0, 105.0, 55.0, 90.0, 0.0])


def held_loads(held):
    """Return active pocket-tray loads as a list while staying compatible with legacy single-item dicts."""
    if not held:
        return []
    if isinstance(held.get('loads'), list):
        return list(held['loads'])
    if held.get('item'):
        return [{'item': held['item'], 'item_id': held.get('item_id', ''),
                 'in_base_tray': bool(held.get('in_base_tray', False))}]
    return []


def sync_held_loads(held, loads):
    """Write loads back to executor.held keeping top-level single-item keys aligned."""
    if not loads:
        held.clear()
        return
    first = loads[0]
    held['loads'] = list(loads)
    held['item'] = first['item']
    held['item_id'] = first['item_id']
    held['in_base_tray'] = bool(first.get('in_base_tray', False))


def select_stock_prim(calibration, held):
    """Choose the first candidate shelf prim not already loaded inside the robot tray."""
    used = {entry['item'] for entry in held_loads(held)}
    candidates = calibration.get('candidate_prims') or [calibration['object_prim']]
    for prim in candidates:
        if prim not in used:
            return prim
    return ''


def suction_can_load(held, item_id, skills_cfg=None):
    """Check whether adding item_id stays within one-trip tray capacity and all existing loads are seated."""
    loads = held_loads(held)
    if any(not entry.get('in_base_tray') for entry in loads):
        return False
    cfg = load_common('manipulation/skills.yaml') if skills_cfg is None else skills_cfg
    capacity = cfg.get('suction_trip_capacity') or (('L', 'L'), ('L', 'S', 'S'), ('S', 'S', 'S'))
    return suction_fits_trip([entry['item_id'] for entry in loads] + [item_id], capacity)

def stock_station_matches(base_position, base_quat, key, position_tol, yaw_tol):
    expected = location(key)
    rotation = _quat_to_rotm(base_quat)
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return (np.linalg.norm(base_position[:2] - expected[:2]) <= position_tol
            and abs(math.remainder(yaw - expected[2], math.tau)) <= yaw_tol)


def stock_at_dock(base_position, base_quat, calibration):
    bounds = _live_world_aabb(calibration['object_prim'])
    if bounds is None:
        return False
    center = (bounds[0][:2] + bounds[1][:2]) / 2
    yaw = location(calibration['stock_pick']['location'])[2]
    goal = _stock_geometry.stock_dock(center, yaw, robot_model()['arm_forward_m'], calibration['reach_m'])
    rotation = _quat_to_rotm(base_quat)
    actual_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    pos_tol = float(calibration.get('dock_position_tolerance_m', calibration['position_tolerance_m']))
    yaw_tol = float(calibration.get('dock_yaw_tolerance_rad', calibration['yaw_tolerance_rad']))
    return (np.linalg.norm(base_position[:2] - goal[:2]) <= pos_tol
            and abs(math.remainder(actual_yaw - goal[2], math.tau)) <= yaw_tol)


def stock_front_target(motion, base_position, camera_path, tcp_path, calibration):
    bounds = _live_world_aabb(calibration['object_prim'])
    tcp, camera = world_pose(tcp_path), world_pose(camera_path)
    if bounds is None or tcp is None or camera is None:
        raise ValueError('missing stock front observation geometry')
    center = (bounds[0] + bounds[1]) / 2
    aim, _ = _stock_geometry.stock_front_camera(base_position[:2], center[:2], calibration['reach_m'],
                                                 calibration['stock_pick']['scan_camera_z_m'])
    aim = np.asarray(aim)
    forward = center - aim
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, (0., 0., 1.))
    right /= np.linalg.norm(right)
    orientation = np.column_stack((right, np.cross(right, forward), -forward))
    position, rotation = camera_tcp_target(tcp[0], _quat_to_rotm(tcp[1]), camera[0],
                                            _quat_to_rotm(camera[1]), aim, orientation)
    q = _rotm_to_quat(rotation)
    if not motion.can_reach(position, q):
        raise ValueError('stock front scan camera cannot reach its view')
    return position, q


def stock_observation_target(motion, base_quat, calibration):
    """Use the #79 pre-top view relative to the live upper face of the registered box."""
    bounds = _live_world_aabb(calibration['object_prim'])
    if bounds is None or not np.isfinite(bounds).all():
        raise ValueError('missing registered stock geometry')
    lo, hi = bounds
    height = float(calibration['stock_camera_above_top_m'])
    if not math.isfinite(height) or height <= 0.:
        raise ValueError('invalid stock observation height')
    base_rot = _quat_to_rotm(yaw_quat(base_quat))
    center_xy = (lo[:2] + hi[:2]) / 2
    target = np.r_[center_xy, hi[2] + height]
    th = math.radians(-16.0)
    c_th, s_th = math.cos(th), math.sin(th)
    ry_obs = np.array([[c_th, 0., s_th], [0., 1., 0.], [-s_th, 0., c_th]])
    obs_orientation = _rotm_to_quat(base_rot @ ry_obs @ R_DOWN)
    grasp_orientation = _rotm_to_quat(base_rot @ R_DOWN)
    grasp = np.r_[center_xy, hi[2] + 0.002]
    if not motion.can_reach(target, obs_orientation) or not motion.can_reach(grasp, grasp_orientation):
        raise ValueError('stock target out of reach from current station')
    return target, obs_orientation


class SuctionTransfer(ArmTask):
    recovery_prefix = 'suction'

    def __init__(self, *args, executor, **kwargs):
        self.gripper = executor.surface_gripper
        self.node = executor.link.node
        self.retreat = None
        self.camera = executor.toolbox_camera
        cfg = executor.cfg
        if self.gripper is None or cfg.get('tray_profile') != 'pocket' or cfg.get('grasp_mode') != 'physics':
            raise ValueError('suction_runtime_unavailable')
        try:
            skills_cfg = load_common('manipulation/skills.yaml')
            all_profiles = skills_cfg.get('suction_transfers', {})
            self.skills_cfg = skills_cfg
            loads = held_loads(executor.held)
            if args[1] == 'pick':
                item = args[2]
                base_profile = all_profiles[executor.rcfg['name']][item]
                selected = select_stock_prim(base_profile, executor.held)
                if not selected:
                    raise ValueError('suction_no_candidate_prim')
                self.calibration = {**base_profile, 'object_prim': selected}
            else:
                requested = args[2].partition(':')[2] if isinstance(args[2], str) and args[2].startswith('tray:') else ''
                match = next((e for e in reversed(loads) if not requested or e['item_id'] == requested), None)
                if match is None:
                    raise ValueError('suction_load_missing')
                item = match['item_id']
                self.calibration = {**all_profiles[executor.rcfg['name']][item], 'object_prim': match['item']}
            self.object = self.calibration['object_prim']
            self.inflight = False
            self.verified_pose = None
            self.min_lift = float(self.calibration['min_lift_m'])
            self.position_tol = float(self.calibration['position_tolerance_m'])
            self.yaw_tol = float(self.calibration['yaw_tolerance_rad'])
            self.observation_tol = float(self.calibration['observation_tolerance_m'])
            self.load_tol = float(self.calibration['load_drift_m'])
            self.surface_tol = float(self.calibration['surface_tolerance_m'])
            self.settle_time = float(self.calibration['release_settle_sim_s'])
            self.contact_lag = float(self.calibration['contact_lag_m'])
            self.contact_stall = float(self.calibration['contact_stall_limit_m'])
            self.box_height = float(size_m(item)[2])
            self.settle_since = None
        except (KeyError, ValueError, TypeError) as exc:
            raise ValueError('suction_calibration_missing') from exc
        if (item not in ('stock_box_l', 'stock_box_s') or not isinstance(self.object, str)
                or not self.object.startswith('/World/LargeWarehouse/')
                or not all(math.isfinite(v) and v > 0 for v in
                           (self.min_lift, self.position_tol, self.yaw_tol, self.observation_tol,
                            self.load_tol, self.surface_tol, self.settle_time,
                            self.contact_lag, self.contact_stall, self.box_height))):
            raise ValueError('suction_calibration_invalid')
        self.item = item
        self.kind = item[-1].upper()
        self.incoming = self.object
        self.compacted = set()
        self.expected_occupants = None
        self.compacting = False
        super().__init__(*args, **kwargs)

    def step(self, sim_now):
        self.sim_time = sim_now
        try:
            super().step(sim_now)
        except (RuntimeError, ValueError, TypeError, IndexError, KeyError, AttributeError) as exc:
            print(f'[suction] {self.cid}: {exc}', flush=True)
            self.done, self.ok, self.reason = True, False, 'suction_motion_unverifiable'

    @property
    def requires_manual_recovery(self):
        return self.inflight or (self.op == "place" and any(e.get("item") == self.incoming for e in held_loads(self.held)))

    def close(self):
        if self.retreat is not None:
            self.retreat.close()
            self.retreat = None
        if not self.inflight:
            self.m._gripping = False
        # An unverified attachment stays untouched until the operator reconciles it.

    def _station(self, key):
        pos_tol = float(self.calibration.get('workbench_position_tolerance_m', self.position_tol))
        yaw_tol = float(self.calibration.get('workbench_yaw_tolerance_rad', self.yaw_tol))
        return stock_station_matches(self.base_p, self.base_yaw, key, pos_tol, yaw_tol)

    def _move(self, name, point, orientation, *, attached=False):
        move = partial(self.m.goto, np.asarray(point, dtype=float), orientation)
        return name, self._with_load(move) if attached else move

    def _timed_path(self, target, orientation, speed, *, contact=False, descent=False, arc=None):
        """Advance #79 arm-only geometry through the existing joint-drive limits."""
        start = started = duration = None
        contact_stop = False

        def step():
            nonlocal start, started, duration, contact_stop
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is None:
                return 'fail'
            if start is None:
                start, started = tcp[0].copy(), self.sim_time
                travel = start - target
                if descent and (travel[2] <= 0 or np.linalg.norm(travel[:2]) > max(self.surface_tol, 0.025)):
                    return 'fail'
                length = arc[-1] if arc is not None else float(np.linalg.norm(travel))
                duration = max(0.15, 1.875 * length / speed)
            elapsed = self.sim_time - started
            fraction = min(1., max(0., elapsed / duration))
            progress = min_jerk(fraction)
            command = (arc_point(self.arm_origin, start, arc, progress) if arc is not None
                       else start + progress * (target - start))
            eff_lag = max(self.contact_lag, 0.014)
            contact_stop = contact_stop or (contact and contact_detected(progress, tcp[0], command, eff_lag))
            if contact_stop:
                if hasattr(self.m, 'hold_current'):
                    self.m.hold_current()
                return 'done' if np.linalg.norm(tcp[0] - target) <= self.contact_stall else 'fail'
            status = self.m.track(command, orientation) if hasattr(self.m, 'track') else self.m.goto(command, orientation)
            if fraction < 1 and status == 'done':
                return 'running'
            if fraction >= 1 and elapsed >= duration + 0.35 and np.linalg.norm(tcp[0] - target) <= 0.018:
                return 'done'
            return status

        return self._with_load(step)

    def _upright(self):
        pose = world_pose(self.object)
        return pose is not None and _quat_to_rotm(pose[1])[2, 2] > math.cos(math.radians(5.0))

    def _load_pose(self):
        box = world_pose(self.object)
        tcp = world_pose(self.rcfg['tcp_prim'])
        if box is None or tcp is None:
            raise ValueError('suction_load_pose_missing')
        return _quat_to_rotm(tcp[1]).T @ (box[0] - tcp[0])

    def _with_load(self, move):
        def step():
            drift = float(np.linalg.norm(self._load_pose() - self.verified_pose))
            if drift > self.load_tol:
                self.reason = 'suction_load_lost_unverifiable'
                return 'fail'
            st, targets = read_attachment(self.gripper)
            if targets and any(p != self.object and not p.startswith(self.object + '/') for p in targets):
                self.reason = 'suction_wrong_attachment_unverifiable'
                return 'fail'
            attached_ok = is_attached(st, targets, self.object) or (
                bool(targets) and st in ('1', '2', 'Closing', 'Closed')
            )
            if attached_ok:
                self._loss_since = None
            else:
                if getattr(self, '_loss_since', None) is None:
                    self._loss_since = self.sim_time
                    self.gripper.apply_gripper_action([1.0])
                elif self.sim_time - self._loss_since >= 0.20:
                    self.reason = 'suction_load_lost_unverifiable'
                    return 'fail'
            return move()
        return step

    def _attach(self):
        if self._command is None:
            # This boundary makes a timeout or cancel conservative even before ACK.
            self.inflight = True
            self._attach_ok_since = None
            self._loss_since = None
            self._command = SuctionCommand(self.gripper, self.object, True)
        status, _, _ = self._command.step()
        if status == 'unexpected_target':
            self.reason = 'suction_wrong_attachment_unverifiable'
            return 'fail'
        if status == 'done':
            if getattr(self, '_attach_ok_since', None) is None:
                self._attach_ok_since = self.sim_time
            if self.sim_time - self._attach_ok_since < 0.30:
                return 'running'
            self.m._gripping = True
            self.verified_pose = self._load_pose()
            self._initial_height = world_pose(self.object)[0][2]
            self._command = None
            return 'done'
        self._attach_ok_since = None
        return status

    def _lifted(self):
        if world_pose(self.object)[0][2] - self._initial_height < self.min_lift:
            self.reason = 'suction_lift_unverifiable'
            return 'fail'
        return 'done'

    def _release_suction(self):
        if self._command is None:
            self._command = SuctionCommand(self.gripper, self.object, False)
        status, _, _ = self._command.step()
        if status == 'done':
            self.m._gripping = False
            self._command = None
        return status

    def _verify_resting(self, surface, *, seated):
        box = _live_world_aabb(self.object)
        support = _live_world_aabb(surface)
        if (box is None or support is None or not is_released(*read_attachment(self.gripper))
                or not self._inside_on_surface(box, support) or not self._upright()):
            self.settle_since = None
            return 'running'   # The existing step timer bounds settling.
        if self.settle_since is None:
            self.settle_since = self.sim_time
        if self.sim_time - self.settle_since < self.settle_time:
            return 'running'
        if self._occupants(surface, (box[0][:2], box[1][:2])):
            return self._reject('suction_settled_load_overlap_unverifiable')
        if not self.compacting:
            loads = held_loads(self.held)
            if seated:
                if not any(e['item'] == self.object for e in loads):
                    loads.append({'item': self.object, 'item_id': self.item, 'in_base_tray': True})
                sync_held_loads(self.held, loads)
            else:
                sync_held_loads(self.held, [e for e in loads if e['item'] != self.object])
        self.inflight = False
        return 'done'

    def _inside_on_surface(self, box, support, *, pre_release=False):
        bottom, top = box
        lo, hi = support
        xy_tol = max(self.surface_tol, 0.025)
        z_tol = max(self.surface_tol, 0.045 if pre_release else 0.032)
        return bool((bottom[:2] >= lo[:2] - xy_tol).all() and (top[:2] <= hi[:2] + xy_tol).all()
                    and -0.015 <= float(bottom[2] - hi[2]) <= z_tol)

    def _append(self, steps):
        self.steps[self.i + 1:self.i + 1] = steps

    def _support(self, path):
        bounds = _live_world_aabb(path)
        if bounds is None or not np.isfinite(bounds).all():
            raise ValueError(f'missing suction support: {path}')
        return bounds

    def _occupants(self, surface, region=None):
        from pxr import UsdPhysics

        lo, hi = self._support(surface)
        if region is not None:
            lo_xy = np.asarray(region[0], dtype=float) + 0.012
            hi_xy = np.asarray(region[1], dtype=float) - 0.012
        else:
            lo_xy, hi_xy = lo[:2], hi[:2]
        occupants = {}
        for prim in _stage().Traverse():
            path = str(prim.GetPath())
            if (path == self.object or path == surface or surface.startswith(path + '/')
                    or path.startswith(self.rcfg['prim'] + '/')
                    or not prim.HasAPI(UsdPhysics.RigidBodyAPI)):
                continue
            box = _live_world_aabb(path)
            if box is None:
                continue
            bottom, top = box
            if ((bottom[:2] < hi_xy).all() and (top[:2] > lo_xy).all()
                    and hi[2] < top[2] and bottom[2] < hi[2] + max(d[2] for d in BOX.values())):
                occupants[path] = box
        return occupants

    def _capture(self, action):
        settled = None

        def step():
            nonlocal settled
            if settled is None:
                if not self.camera.prepare_capture():
                    return 'fail'
                settled = self.sim_time
                return 'running'
            if self.sim_time - settled < max(0.25, 40 / 240):
                return 'running'
            frame = self.camera.read_rgbd()
            pose = world_pose(self.camera.cam_prim)
            if frame is None or pose is None:
                return 'running'
            return action(*frame, pose[0], _quat_to_rotm(pose[1]))

        return step

    def _scan_steps(self, consume):
        def read(rgb, depth, fx, fy, cpos, rotation):
            if not check_tray_visibility(depth, cpos, rotation, fx, fy, *self.tray_frame):
                return self._reject('suction_pocket_visibility_unverified')
            boxes = scan_tray(depth, cpos, rotation, fx, fy, *self.tray_frame, rgb=rgb)
            return consume(self._match_pocket(boxes))

        return [('suction_scan_home', self.m.home),
                ('suction_pocket_camera', self._pocket_camera_goal()),
                ('suction_pocket_scan', self._capture(read))]

    def _pocket_camera_goal(self):
        goal = None

        def move():
            nonlocal goal
            if goal is None:
                tcp = world_pose(self.rcfg['tcp_prim'])
                camera = world_pose(self.camera.cam_prim)
                if tcp is None or camera is None:
                    return self._reject('suction_camera_geometry_unavailable')
                aim = self.tray_top + (0., 0., self.tray_camera_height)
                target, rotation = camera_tcp_target(tcp[0], _quat_to_rotm(tcp[1]),
                                                      camera[0], _quat_to_rotm(camera[1]),
                                                      aim, self.tray_frame[1])
                goal = target, _rotm_to_quat(rotation)
                if not self.m.can_reach(*goal):
                    return self._reject('suction_pocket_camera_unreachable')
            return self.m.goto(*goal)

        return move

    def _match_pocket(self, boxes):
        bodies = self._occupants(self.tray)
        incoming_box = _live_world_aabb(self.incoming)
        if incoming_box is not None and self._inside_on_surface(incoming_box, self._support(self.tray)):
            bodies[self.incoming] = incoming_box
        remaining = set(bodies)
        matches = []
        for box in boxes:
            point = self._tray_point(box['x_m'], box['y_m'], box['top_z_m'])
            candidates = []
            for path in remaining:
                if not (path.startswith('/World/LargeWarehouse/') and path.endswith('_' + box['kind'])):
                    continue
                lo, hi = bodies[path]
                if np.linalg.norm(point - np.r_[(lo[:2] + hi[:2]) / 2, hi[2]]) <= max(self.observation_tol, 0.065):
                    candidates.append(path)
            if len(candidates) != 1:
                raise ValueError('Pocket RGB-D observation has no unique physical match')
            path = candidates[0]
            remaining.remove(path)
            matches.append({**box, 'id': path})
        if remaining:
            raise ValueError('Pocket scan did not resolve all occupancy')
        return matches

    def _tray_point(self, x, y, z):
        origin, rotation, _ = self.tray_frame
        return origin + rotation @ np.array([x, y, z])

    def _reject(self, reason):
        self.reason = reason
        return 'fail'

    def _configure_geometry(self):
        base = world_pose(self.rcfg['prim'] + '/mid_mount')
        arm_base = world_pose(self.m.base) if self.m._ready() else None
        if base is None or arm_base is None:
            return 'fail'
        origin, quat = base
        rotation = _quat_to_rotm(quat)
        if rotation[2, 2] < math.cos(self.yaw_tol):
            return self._reject('suction_pedestal_not_level')
        lo, hi = self._support(self.tray)
        top = np.r_[(lo[:2] + hi[:2]) / 2, hi[2]]
        self.tray_frame = origin, rotation, float((rotation.T @ (top - origin))[2])
        self.arm_origin = arm_base[0]
        self.tray_top = top
        self.down = _rotm_to_quat(rotation @ R_DOWN)
        return 'done'

    def _acquire(self, top, lift, *, ordinary):
        pre = 0.15 if self.op == 'pick' and not self.compacting else 0.12
        lift_goal = None

        def lift_from_attachment():
            nonlocal lift_goal
            if lift_goal is None:
                tcp = world_pose(self.rcfg['tcp_prim'])
                if tcp is None:
                    return 'fail'
                lift_goal = tcp[0] + (0., 0., lift), tcp[1]
            return self.m.goto(*lift_goal)

        steps = [self._move('suction_pre_grasp', top + (0., 0., pre), self.down),
                 self._move('suction_grasp_point', top + (0., 0., 0.002), self.down),
                 ('suction_attach', self._attach),
                 ('suction_lift', self._with_load(lift_from_attachment))]
        if ordinary:
            steps.append(('suction_verify_lift', self._with_load(self._lifted)))
        return steps

    def _place_steps(self, top, orientation, surface, *, seated, retreat, speed=0.03):
        endpoint = top + (0., 0., 0.008)

        def verify_column():
            tcp = world_pose(self.rcfg['tcp_prim'])
            box = _live_world_aabb(self.object)
            if tcp is None or box is None or not self._upright():
                return self._reject('suction_descent_column_unverified')
            shift = endpoint[:2] - tcp[0][:2]
            projected = box[0][:2] + shift, box[1][:2] + shift
            lo, hi = self._support(surface)
            xy_tol = max(self.surface_tol, 0.025)
            if ((projected[0] < lo[:2] - xy_tol).any() or (projected[1] > hi[:2] + xy_tol).any()
                    or self._occupants(surface, projected)):
                return self._reject('suction_descent_column_blocked')
            return 'done'

        def verify():
            box = _live_world_aabb(self.object)
            sup = self._support(surface)
            inside = box is not None and self._inside_on_surface(box, sup, pre_release=True)
            up = self._upright()
            occ = self._occupants(surface, (box[0][:2], box[1][:2])) if box is not None else {}
            if not inside or not up or occ:
                print(
                    f'[suction] seat_clear failed: obj={self.object} inside={inside} up={up} '
                    f'occ={list(occ)} box={None if box is None else [box[0].round(4).tolist(), box[1].round(4).tolist()]} '
                    f'sup={[sup[0].round(4).tolist(), sup[1].round(4).tolist()]}',
                    flush=True,
                )
                return self._reject('suction_contact_before_seating_unverifiable')
            return 'done'

        return [
            ('suction_descent_column', self._with_load(verify_column)),
            ('suction_contact_descent', self._timed_path(endpoint, orientation, speed, contact=True, descent=True)),
            ('suction_seat_clear', self._with_load(verify)),
            ('suction_release', self._release_suction),
            self._move('suction_retreat', top + (0., 0., retreat), orientation),
            ('suction_settle', partial(self._verify_resting, surface, seated=seated)),
        ]

    def _finish_compaction(self):
        self.object = self.incoming
        self.compacting = False
        self.settle_since = None
        return 'done'

    def _plan_pocket(self, boxes):
        from suction.multi_box_plan import Placement

        occupants = {box['id'] for box in boxes}
        if self.incoming in occupants or (self.expected_occupants is not None and occupants != self.expected_occupants):
            return self._reject('suction_pocket_contents_changed_unverifiable')
        self.expected_occupants = occupants
        plan = plan_compaction(boxes, (self.incoming, self.kind), position_tolerance_m=0.)
        slot = plan['incoming']
        direct_fit = False
        if boxes:
            max_occ_y = max(float(b['y_m']) + BOX[b['kind']][1] / 2.0 for b in boxes)
            cand_y = max_occ_y + max(CLEARANCE, 0.015) + slot.y_size_m / 2.0
            if cand_y + slot.y_size_m / 2.0 <= TRAY_Y[1] - 0.015:
                slot = Placement(slot.box_id, slot.kind, slot.center_x_m, cand_y, slot.x_size_m, slot.y_size_m)
                direct_fit = True
        pending = [] if direct_fit else [
            move for move in gap_moves(plan, boxes, 0.003 if self.compacted else 0.008)
            if move['id'] not in self.compacted
        ]
        if pending:
            move = next((m for m in pending if not m['swept_box_blockers']), None)
            if move is None:
                return self._reject('suction_compaction_sweep_blocked')
            self._append(self._compact(next(b for b in boxes if b['id'] == move['id']), move))
            return 'done'
        for box in boxes:
            sx, sy, _ = BOX[box['kind']]
            if (abs(box['x_m'] - slot.center_x_m) < (sx + slot.x_size_m) / 2 + CLEARANCE
                    and abs(box['y_m'] - slot.center_y_m) < (sy + slot.y_size_m) / 2 + CLEARANCE):
                return self._reject('suction_incoming_slot_occupied')
        self.slot, self.pocket_occupied = slot, bool(boxes)
        self._append([('suction_stock_scan_home', self.m.home),
                      ('suction_stock_clear_in', lambda: self.m.goto_joints(_STOCK_TOP_CLEAR_Q)),
                      ('suction_stock_camera', self._move_to_stock_camera),
                      ('suction_stock_rescan', self._capture(self._stock_pick_steps))])
        return 'done'

    def _compact(self, source, move):
        self.object = source['id']
        self.compacting = True
        self.compacted.add(self.object)
        _, _, floor = self.tray_frame
        top = self._tray_point(source['x_m'], source['y_m'], source['top_z_m'])
        push = self._tray_point(source['x_m'], compaction_push_y(source['y_m'], move['target_y_m']),
                                floor + BOX[source['kind']][2])

        def finish_push():
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is None:
                return 'fail'
            seat = np.r_[tcp[0][:2], push[2]]
            self._append([*self._place_steps(seat, self.down, self.tray, seated=True, retreat=0.20, speed=0.02),
                          ('suction_compaction_done', self._finish_compaction),
                          *self._scan_steps(self._plan_pocket)])
            return 'done'

        return [*self._acquire(top, 0.06, ordinary=False),
                ('suction_compact_push', self._timed_path(push + (0., 0., 0.06), self.down, 0.02, contact=True)),
                ('suction_compact_seat', self._with_load(finish_push))]

    def _move_to_stock_camera(self):
        if not hasattr(self, 'stock_camera_goal'):
            self.stock_camera_goal = stock_observation_target(self.m, self.base_yaw, self.calibration)
        return self.m.goto(*self.stock_camera_goal)

    def _stock_pick_steps(self, rgb, depth, fx, fy, position, rotation):
        # Pocket compaction can outlast the initial Detect snapshot.
        candidates = detect_horizontal_box(depth, position, rotation, fx, fy, size_m(self.item),
                                           tolerance=self.observation_tol, rgb=rgb)
        box = self._support(self.incoming)
        expected = np.r_[(box[0][:2] + box[1][:2]) / 2, box[1][2]]
        matches = [np.asarray(c['center_world_m']) for c in candidates
                   if np.linalg.norm(np.asarray(c['center_world_m']) - expected) <= self.observation_tol
                   and np.linalg.norm(np.asarray(c['center_world_m']) - (0., 0., self.box_height / 2)
                                      - self.seed_center) <= self.observation_tol]
        if not matches or any(np.linalg.norm(p - matches[0]) > self.observation_tol for p in matches[1:]):
            return self._reject('suction_stock_rescan_unverified')
        top = matches[0]
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return self._reject('suction_stock_tcp_unverified')
        steps = [self._move('suction_raise_clearance', shelf_clearance(tcp[0], top[2]), tcp[1]),
                 *self._acquire(top, 0.15, ordinary=True),
                 ('suction_loaded_retreat', self._with_load(self._loaded_retreat)),
                 ('suction_tray_swing', self._with_load(self._joint_step(tray_swing)))]
        if self.kind == 'L':
            steps.append(('suction_large_quarter_turn', self._with_load(self._joint_step(wrist_quarter_turn))))
        self._append([*steps, ('suction_insert_pocket', self._with_load(self._insert_pocket))])
        return 'done'

    def _loaded_retreat(self):
        from suction import stock_retreat

        if self.retreat is None:
            self.retreat = stock_retreat.StockRetreat(self, self.node)
        if self.retreat.step() != 'done':
            return 'running'
        self.retreat.close()
        self.retreat = None
        # The rotation and insertion must use the pedestal frame after withdrawal.
        return self._configure_geometry()

    def _joint_step(self, choose):
        target = None

        def step():
            nonlocal target
            if target is None:
                joints = self.m._positions(self.m.arm)
                limits = self.m.limits[self.m.arm]
                if choose is tray_swing:
                    tcp = world_pose(self.rcfg['tcp_prim'])
                    if tcp is None:
                        return 'fail'
                    target = tray_swing(joints, limits, self.arm_origin, tcp[0], self.tray_top)
                else:
                    target = choose(joints, limits)
                if target is None:
                    return self._reject('suction_joint_limit')
            return self.m.goto_joints(target)

        return step

    def _aligned_box_placement(self, tcp, ref_rotation):
        """Square the held box to ref_rotation's cardinal XY axes, level Z_tcp down, and return (quat, tcp_to_box_xy)."""
        box_pose = world_pose(self.object)
        box_bounds = _live_world_aabb(self.object)
        if box_pose is None or box_bounds is None:
            return tcp[1], np.zeros(2, dtype=float)
        R_tcp = _quat_to_rotm(tcp[1])
        R_box = _quat_to_rotm(box_pose[1])
        R_box_local = ref_rotation.T @ R_box
        ang = math.atan2(float(R_box_local[1, 0]), float(R_box_local[0, 0]))
        target_ang = round(ang / (math.pi / 2.0)) * (math.pi / 2.0)
        dyaw = (target_ang - ang + math.pi) % (2.0 * math.pi) - math.pi
        h = np.array([float(R_tcp[0, 0]), float(R_tcp[1, 0])], dtype=float)
        hn = float(np.linalg.norm(h))
        h = np.array([1.0, 0.0], dtype=float) if hn < 1e-6 else (h / hn)
        c, s = math.cos(dyaw), math.sin(dyaw)
        x_ax = np.array([c * h[0] - s * h[1], s * h[0] + c * h[1], 0.0], dtype=float)
        z_ax = np.array([0.0, 0.0, -1.0], dtype=float)
        R_aligned = np.column_stack((x_ax, np.cross(z_ax, x_ax), z_ax))
        R_delta = R_aligned @ R_tcp.T
        box_center = 0.5 * (box_bounds[0] + box_bounds[1])
        off = R_delta @ (box_center - tcp[0])
        return _rotm_to_quat(R_aligned), np.asarray(off[:2], dtype=float)

    def _insert_pocket(self):
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return 'fail'
        orientation, box_off_xy = self._aligned_box_placement(tcp, self.tray_frame[1])
        slot = self.slot
        slot_y = float(slot.center_y_m)
        if not self.pocket_occupied and slot_y - slot.y_size_m / 2.0 < TRAY_Y[0] + 0.015:
            slot_y = min(TRAY_Y[1] - 0.015 - slot.y_size_m / 2.0, TRAY_Y[0] + 0.015 + slot.y_size_m / 2.0)
        _, _, floor = self.tray_frame
        top = self._tray_point(slot.center_x_m, slot_y, floor + self.box_height)
        top[:2] -= box_off_xy
        steps = []
        if self.pocket_occupied:
            steps.append(self._move('suction_pocket_clear_lift', tcp[0] + (0., 0., 0.20),
                                    orientation, attached=True))
        for stage, y, height in pocket_approach(
                self.kind, slot_y, slot.y_size_m, TRAY_Y[1], self.pocket_occupied):
            target = self._tray_point(slot.center_x_m, y, floor + self.box_height + height)
            target[:2] -= box_off_xy
            if stage == 'tray_slide':
                steps.append(('suction_small_entry_slide', self._timed_path(target, orientation, 0.03, contact=True)))
            else:
                steps.append(self._move('suction_' + stage, target, orientation, attached=True))
        self._append([*steps, *self._place_steps(top, orientation, self.tray, seated=True, retreat=0.25)])
        return 'done'

    def _worker_target(self):
        surface = self.bench['surface_prim']
        lo, hi = self._support(surface)
        if abs(hi[2] - self.bench['table_z_m']) > self.surface_tol:
            raise ValueError('worker tray height unverified')
        box_lo, box_hi = self._support(self.incoming)
        # The arc preserves wrist orientation. Use the current world footprint at this dock.
        sx, sy = np.maximum(box_hi[:2] - box_lo[:2], 0.)
        if min(sx, sy) <= 0.:
            raise ValueError('missing worker tray load footprint')
        bounds = lo[0], hi[0], lo[1], hi[1]
        rows = math.floor((hi[1] - lo[1] - WORKER_TRAY_GAP) / (sy + WORKER_TRAY_GAP))
        for offset in self.bench['column_offsets_x_m']:
            x = float(lo[0] + offset)
            if rows < 1 or not lo[0] + sx / 2 <= x <= hi[0] - sx / 2:
                continue
            slots = plan_worker_tray_slots([[self.kind] * rows], bounds=bounds,
                                           columns=(x,), footprints={self.kind: (sx, sy)})[0]
            for slot in slots:
                center = np.array([slot.center_x_m, slot.center_y_m])
                half = np.array([slot.x_size_m, slot.y_size_m]) / 2
                target = np.r_[center, hi[2] + self.box_height]
                if (not self._occupants(surface, (center - half - CLEARANCE, center + half + CLEARANCE))
                        and self.m.can_reach(target + (0., 0., 0.08), self.down)
                        and self.m.can_reach(target + (0., 0., 0.008), self.down)):
                    return target
        raise ValueError('no unoccupied reachable worker tray slot')

    def _plan_regrasp(self, boxes):
        source = next((box for box in boxes if box['id'] == self.incoming), None)
        if source is None:
            return self._reject('suction_pocket_regrasp_unverified')
        self.drop_top = self._worker_target()
        top = self._tray_point(source['x_m'], source['y_m'], source['top_z_m'])
        self._append([*self._acquire(top, 0.30, ordinary=True),
                      ('suction_plan_worker_arc', self._with_load(self._worker_arc))])
        return 'done'

    def _worker_arc(self):
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return 'fail'
        orientation, box_off_xy = self._aligned_box_placement(tcp, np.eye(3))
        nose = _quat_to_rotm(self.base_yaw)
        angle = math.atan2(nose[1, 0], nose[0, 0])
        reach = float(self.calibration['reach_m'])
        target = self.drop_top.copy()
        target[:2] -= box_off_xy
        radius = float(np.clip(np.linalg.norm(target[:2] - self.arm_origin[:2]), 0.45, reach))
        arc = arc_parameters(self.arm_origin, tcp[0], angle, radius, target[2] + 0.15)
        end = arc_point(self.arm_origin, tcp[0], arc, 1.)
        self._append([('suction_worker_continuous_arc', self._timed_path(end, orientation, 0.15, arc=arc)),
                      self._move('suction_worker_hover', target + (0., 0., 0.08), orientation, attached=True),
                      *self._place_steps(target, orientation, self.bench['surface_prim'], seated=False, retreat=0.25),
                      ('suction_place_clear_out', lambda: self.m.goto_joints(_WORKER_TRAY_CLEAR_Q))])
        return 'done'

    def _plan(self):
        self._command = None
        try:
            if not is_released(*read_attachment(self.gripper)):
                self.inflight = True
                return self._fail_plan('suction_gripper_not_open_unverifiable')
        except (RuntimeError, IndexError, TypeError, AttributeError):
            self.inflight = True
            return self._fail_plan('suction_gripper_not_open_unverifiable')
        if self.camera is None or (self.calibration.get('arm_path_surveyed') is not True
                                   and not self.cfg.get('stock_validation')):
            return self._fail_plan('suction_station_survey_required')
        try:
            self.tray = self.calibration['tray_surface_prim']
            if not self.tray.startswith(self.rcfg['prim'] + '/'):
                raise ValueError('wrong robot tray')
            self._support(self.tray)
            self.tray_camera_height = float(self.calibration['tray_camera_height_m'])
            reach = float(self.calibration['reach_m'])
            if not math.isfinite(reach) or reach < 0.45:
                raise ValueError('invalid suction workspace reach')
            stations = self.calibration['workbenches']
            if not stations or not 0. < self.tray_camera_height < math.inf:
                raise ValueError('incomplete arm survey')
            for bench in stations.values():
                columns = np.asarray(bench['column_offsets_x_m'], dtype=float)
                if columns.ndim != 1 or not columns.size or not np.isfinite(columns).all():
                    raise ValueError('worker tray columns uncalibrated')
                self._support(bench['surface_prim'])
            if self.op == 'pick':
                observed = self._cv_pose_world()
                obj = self._support(self.object)
                if (not suction_can_load(self.held, self.item, self.skills_cfg)
                        or observed is None or not stock_at_dock(self.base_p, self.base_yaw, self.calibration)
                        or np.linalg.norm(observed[0] - (obj[0] + obj[1]) / 2) > self.observation_tol
                        or abs(obj[1][2] - obj[0][2] - self.box_height) > self.surface_tol or not self._upright()):
                    return self._fail_plan('suction_observation_or_station_unverified')
                self.stock_camera_goal = stock_observation_target(self.m, self.base_yaw, self.calibration)
                self.seed_center = observed[0]
                base_rot = _quat_to_rotm(self.base_yaw)
                actual_yaw = math.atan2(base_rot[1, 0], base_rot[0, 0])
                self.retreat_goal = _stock_geometry.stock_retreat(
                    (float(self.base_p[0]), float(self.base_p[1]), float(actual_yaw))
                )
                if self.node is None:
                    return self._fail_plan('suction_retreat_bridge_unavailable')
                consume = self._plan_pocket
            elif (self.arg in ('tray', f'tray:{self.item}')
                  and any(e['item'] == self.object and e.get('in_base_tray') for e in held_loads(self.held))):
                self.bench = next((profile for name, profile in stations.items() if self._station(name)), None)
                if self.bench is None:
                    return self._fail_plan('suction_workbench_uncalibrated')
                consume = self._plan_regrasp
            else:
                return self._fail_plan('suction_operation_unavailable')
            return [('suction_geometry', self._configure_geometry), *self._scan_steps(consume)]
        except (KeyError, TypeError, ValueError):
            return self._fail_plan('suction_calibration_invalid')
