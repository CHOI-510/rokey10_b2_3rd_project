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


_stock_geometry = _load_module('stock_approach')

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
    return (np.linalg.norm(base_position[:2] - goal[:2]) <= calibration['position_tolerance_m']
            and abs(math.remainder(actual_yaw - goal[2], math.tau)) <= calibration['yaw_tolerance_rad'])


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
    target = np.r_[(lo[:2] + hi[:2]) / 2, hi[2] + height]
    orientation = _rotm_to_quat(_quat_to_rotm(yaw_quat(base_quat)) @ R_DOWN)
    grasp = target.copy()
    grasp[2] = hi[2] + 0.002
    if not motion.can_reach(target, orientation) or not motion.can_reach(grasp, orientation):
        raise ValueError('stock target out of reach from current station')
    return target, orientation


class SuctionTransfer(ArmTask):
    recovery_prefix = 'suction'

    def __init__(self, *args, executor, **kwargs):
        self.gripper = executor.surface_gripper
        self.camera = executor.toolbox_camera
        cfg = executor.cfg
        if self.gripper is None or cfg.get('tray_profile') != 'pocket' or cfg.get('grasp_mode') != 'physics':
            raise ValueError('suction_runtime_unavailable')
        try:
            item = args[2] if args[1] == 'pick' else executor.held['item_id']
            all_profiles = load_common('manipulation/skills.yaml').get('suction_transfers', {})
            self.calibration = all_profiles[executor.rcfg['name']][item]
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
        return self.inflight or (self.op == "place" and self.held.get("item") == self.incoming)

    def close(self):
        # An unverified attachment stays untouched until the operator reconciles it.
        pass

    def _station(self, key):
        return stock_station_matches(self.base_p, self.base_yaw, key, self.position_tol, self.yaw_tol)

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
                if descent and (travel[2] <= 0 or np.linalg.norm(travel[:2]) > self.contact_lag):
                    return 'fail'
                length = arc[-1] if arc is not None else float(np.linalg.norm(travel))
                duration = max(0.15, 1.875 * length / speed)
            fraction = min(1., max(0., (self.sim_time - started) / duration))
            progress = min_jerk(fraction)
            command = (arc_point(self.arm_origin, start, arc, progress) if arc is not None
                       else start + progress * (target - start))
            contact_stop = contact_stop or (contact and contact_detected(progress, tcp[0], command, self.contact_lag))
            if contact_stop:
                return 'done' if np.linalg.norm(tcp[0] - target) <= self.contact_stall else 'fail'
            status = self.m.goto(command, orientation)
            if fraction < 1 and status == 'done':
                return 'running'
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
            if (not is_attached(*read_attachment(self.gripper), self.object)
                    or np.linalg.norm(self._load_pose() - self.verified_pose) > self.load_tol):
                self.reason = 'suction_load_lost_unverifiable'
                return 'fail'
            return move()
        return step

    def _attach(self):
        if self._command is None:
            # This boundary makes a timeout or cancel conservative even before ACK.
            self.inflight = True
            self._command = SuctionCommand(self.gripper, self.object, True)
        status, _, _ = self._command.step()
        if status == 'unexpected_target':
            self.reason = 'suction_wrong_attachment_unverifiable'
            return 'fail'
        if status == 'done':
            self.verified_pose = self._load_pose()
            self._initial_height = world_pose(self.object)[0][2]
            self._command = None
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
            if seated:
                self.held.update(item=self.object, item_id=self.item, in_base_tray=True)
            else:
                self.held.clear()
        self.inflight = False
        return 'done'

    def _inside_on_surface(self, box, support):
        bottom, top = box
        lo, hi = support
        return bool((bottom[:2] >= lo[:2]).all() and (top[:2] <= hi[:2]).all()
                    and abs(bottom[2] - hi[2]) <= self.surface_tol)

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
        lo_xy, hi_xy = region if region is not None else (lo[:2], hi[:2])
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
            if self.sim_time - settled < 40 / 240:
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
                if np.linalg.norm(point - np.r_[(lo[:2] + hi[:2]) / 2, hi[2]]) <= self.surface_tol:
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
            if ((projected[0] < lo[:2]).any() or (projected[1] > hi[:2]).any()
                    or self._occupants(surface, projected)):
                return self._reject('suction_descent_column_blocked')
            return 'done'

        def verify():
            box = _live_world_aabb(self.object)
            if (box is None or not self._inside_on_surface(box, self._support(surface))
                    or not self._upright() or self._occupants(surface, (box[0][:2], box[1][:2]))):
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
        occupants = {box['id'] for box in boxes}
        if self.incoming in occupants or (self.expected_occupants is not None and occupants != self.expected_occupants):
            return self._reject('suction_pocket_contents_changed_unverifiable')
        self.expected_occupants = occupants
        plan = plan_compaction(boxes, (self.incoming, self.kind), position_tolerance_m=0.)
        pending = [move for move in gap_moves(plan, boxes, 0.003 if self.compacted else 0.008)
                   if move['id'] not in self.compacted]
        if pending:
            move = next((m for m in pending if not m['swept_box_blockers']), None)
            if move is None:
                return self._reject('suction_compaction_sweep_blocked')
            self._append(self._compact(next(b for b in boxes if b['id'] == move['id']), move))
            return 'done'
        slot = plan['incoming']
        for box in boxes:
            sx, sy, _ = BOX[box['kind']]
            if (abs(box['x_m'] - slot.center_x_m) < (sx + slot.x_size_m) / 2 + CLEARANCE
                    and abs(box['y_m'] - slot.center_y_m) < (sy + slot.y_size_m) / 2 + CLEARANCE):
                return self._reject('suction_incoming_slot_occupied')
        self.slot, self.pocket_occupied = slot, bool(boxes)
        self._append([('suction_stock_scan_home', self.m.home),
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

        return [*self._acquire(top, 0.04, ordinary=False),
                ('suction_compact_push', self._timed_path(push + (0., 0., 0.04), self.down, 0.02, contact=True)),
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
                 ('suction_confirm_loaded_retreat', self._with_load(self._confirm_loaded_retreat)),
                 ('suction_tray_swing', self._with_load(self._joint_step(tray_swing)))]
        if self.kind == 'L':
            steps.append(('suction_large_quarter_turn', self._with_load(self._joint_step(wrist_quarter_turn))))
        self._append([*steps, ('suction_insert_pocket', self._with_load(self._insert_pocket))])
        return 'done'

    def _confirm_loaded_retreat(self):
        from arm_link import robot_base_path

        base = world_pose(robot_base_path(self.rcfg))
        # The surveyed reverse uses the dock's heading and must finish before J1 rotates.
        if base is None:
            return self._reject('suction_loaded_retreat_unverified')
        goal = self.retreat_goal
        rotation = _quat_to_rotm(base[1])
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        if (np.linalg.norm(base[0][:2] - goal[:2]) > self.position_tol
                or abs(math.remainder(yaw - goal[2], math.tau)) > self.yaw_tol):
            return self._reject('suction_loaded_retreat_unverified')
        return 'done'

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

    def _insert_pocket(self):
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return 'fail'
        orientation = tcp[1]
        slot = self.slot
        _, _, floor = self.tray_frame
        top = self._tray_point(slot.center_x_m, slot.center_y_m, floor + self.box_height)
        steps = []
        if self.pocket_occupied:
            steps.append(self._move('suction_pocket_clear_lift', tcp[0] + (0., 0., 0.20),
                                    orientation, attached=True))
        for stage, y, height in pocket_approach(
                self.kind, slot.center_y_m, slot.y_size_m, TRAY_Y[1], self.pocket_occupied):
            target = self._tray_point(slot.center_x_m, y, floor + self.box_height + height)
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
        nose = _quat_to_rotm(self.base_yaw)
        angle = math.atan2(nose[1, 0], nose[0, 0])
        reach = float(self.calibration['reach_m'])
        radius = float(np.clip(np.linalg.norm(self.drop_top[:2] - self.arm_origin[:2]), 0.45, reach))
        arc = arc_parameters(self.arm_origin, tcp[0], angle, radius, self.drop_top[2] + 0.15)
        end = arc_point(self.arm_origin, tcp[0], arc, 1.)
        target = self.drop_top
        orientation = tcp[1]
        self._append([('suction_worker_continuous_arc', self._timed_path(end, orientation, 0.15, arc=arc)),
                      self._move('suction_worker_hover', target + (0., 0., 0.08), orientation, attached=True),
                      *self._place_steps(target, orientation, self.bench['surface_prim'], seated=False, retreat=0.25)])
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
        if self.camera is None or self.calibration.get('arm_path_surveyed') is not True:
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
                if (self.held or observed is None or not stock_at_dock(self.base_p, self.base_yaw, self.calibration)
                        or np.linalg.norm(observed[0] - (obj[0] + obj[1]) / 2) > self.observation_tol
                        or abs(obj[1][2] - obj[0][2] - self.box_height) > self.surface_tol or not self._upright()):
                    return self._fail_plan('suction_observation_or_station_unverified')
                self.stock_camera_goal = stock_observation_target(self.m, self.base_yaw, self.calibration)
                self.seed_center = observed[0]
                heading = location(self.calibration['stock_pick']['location'])[2]
                dock = _stock_geometry.stock_dock((obj[0][:2] + obj[1][:2]) / 2, heading,
                                                   robot_model()['arm_forward_m'], reach)
                self.retreat_goal = _stock_geometry.stock_retreat(dock)
                # PickPlace holds Drive Gate until the arm has returned. There is no
                # authorized loaded handoff to Nav2 in this atomic action.
                return self._fail_plan('suction_loaded_retreat_handoff_required')
            elif self.arg == 'tray' and self.held.get('item') == self.object and self.held.get('in_base_tray'):
                self.bench = next((profile for name, profile in stations.items() if self._station(name)), None)
                if self.bench is None:
                    return self._fail_plan('suction_workbench_uncalibrated')
                consume = self._plan_regrasp
            else:
                return self._fail_plan('suction_operation_unavailable')
            return [('suction_geometry', self._configure_geometry), *self._scan_steps(consume)]
        except (KeyError, TypeError, ValueError):
            return self._fail_plan('suction_calibration_invalid')
