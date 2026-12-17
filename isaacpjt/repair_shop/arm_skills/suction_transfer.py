"""Pocket suction PickPlace using a live SurfaceGripper and surveyed waypoint sequences."""

import math

import numpy as np

from arm_link import ArmTask, _live_world_aabb, _quat_to_rotm, q_mul, world_pose
from shop_config import load_common, location, size_m
from suction.grip_state import SuctionCommand, is_attached, is_released, read_attachment


def stock_station_matches(base_position, base_quat, key, position_tol, yaw_tol):
    expected = location(key)
    rotation = _quat_to_rotm(base_quat)
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return (np.linalg.norm(base_position[:2] - expected[:2]) <= position_tol
            and abs(math.remainder(yaw - expected[2], math.tau)) <= yaw_tol)


class SuctionTransfer(ArmTask):
    recovery_prefix = 'suction'

    def __init__(self, *args, executor, **kwargs):
        self.gripper = executor.surface_gripper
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
        super().__init__(*args, **kwargs)

    def step(self, sim_now):
        self.sim_time = sim_now
        try:
            super().step(sim_now)
        except (RuntimeError, ValueError, TypeError, IndexError) as exc:
            print(f'[suction] {self.cid}: {exc}', flush=True)
            self.done, self.ok, self.reason = True, False, 'suction_motion_unverifiable'

    @property
    def requires_manual_recovery(self):
        return self.inflight

    def close(self):
        # An unverified attachment stays untouched until the operator reconciles it.
        pass

    def _station(self, key):
        return stock_station_matches(self.base_p, self.base_yaw, key, self.position_tol, self.yaw_tol)

    def _cartesian(self, point):
        offset = np.asarray(point['position_m'], float)
        quat = np.asarray(point['orientation_wxyz'], float)
        if (offset.shape != (3,) or not np.isfinite(offset).all() or quat.shape != (4,)
                or not np.isfinite(quat).all() or not math.isclose(np.linalg.norm(quat), 1, abs_tol=0.01)):
            raise ValueError('suction_waypoint_invalid')
        return self._rel(offset), q_mul(self.base_yaw, quat / np.linalg.norm(quat))

    def _waypoints(self, waypoints, attached=False):
        if not waypoints:
            raise ValueError('suction_waypoints_missing')
        for point in waypoints:
            if 'joints_deg' in point:
                joints = np.deg2rad(point['joints_deg'])
                if joints.shape != (6,) or not np.isfinite(joints).all():
                    raise ValueError('suction_waypoint_invalid')
                move = lambda q=joints: self.m.goto_joints(q)
            else:
                target, orientation = self._cartesian(point)
                move = lambda p=target, q=orientation: self.m.goto(p, q)
            yield ('suction_waypoint', self._with_load(move) if attached else move)

    def _contact_descent(self, target, orientation, surface):
        """Single-box #79 tray_down/front_down with a live support check before release."""
        start = started = duration = None

        def step():
            nonlocal start, started, duration
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is None:
                return 'fail'
            if start is None:
                start = tcp[0].copy()
                travel = start - target
                if travel[2] <= 0 or np.linalg.norm(travel[:2]) > self.contact_lag:
                    self.reason = 'suction_descent_not_vertical'
                    return 'fail'
                started = self.sim_time
                duration = 1.875 * np.linalg.norm(travel) / 0.03
            fraction = min(1., max(0., (self.sim_time - started) / duration))
            progress = fraction**3 * (10. - 15. * fraction + 6. * fraction**2)
            command = start + progress * (target - start)
            contact = progress > 0.15 and np.linalg.norm(tcp[0] - command) > self.contact_lag
            if not contact:
                status = self.m.goto(command, orientation)
                if fraction < 1 or status != 'done':
                    return 'running' if status == 'done' else status
            box, support = _live_world_aabb(self.object), _live_world_aabb(surface)
            if (np.linalg.norm(tcp[0] - target) > self.contact_stall or box is None or support is None
                    or not self._inside_on_surface(box, support) or not self._upright()):
                self.reason = 'suction_contact_before_seating_unverifiable'
                return 'fail'
            return 'done'

        return step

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

    def _plan(self):
        self._command = None
        try:
            released = is_released(*read_attachment(self.gripper))
        except (RuntimeError, IndexError, TypeError, AttributeError):
            released = False
        if not released:
            self.inflight = True
            return self._fail_plan('suction_gripper_not_open_unverifiable')
        try:
            tray = self.calibration['tray_surface_prim']
            if not tray.startswith(self.rcfg['prim'] + '/'):
                raise ValueError('wrong robot tray')
            if self.op == 'pick':
                # Refuse pickup before every registered receiver has a surveyed path.
                retrieve = self.calibration['tray_retrieve']
                list(self._waypoints(retrieve['approach']))
                list(self._waypoints(retrieve['lift'], attached=True))
                receivers = self.calibration['workbenches']
                if not receivers:
                    raise ValueError('missing workbench profiles')
                for bench in receivers.values():
                    if _live_world_aabb(bench['surface_prim']) is None:
                        raise ValueError('missing workbench support')
                    list(self._waypoints(bench['approach'], attached=True))
                    self._cartesian(bench['seat'])
                    list(self._waypoints(bench['retreat']))
                source, destination = self.calibration['stock_pick'], self.calibration['tray_load']
                observed = self._cv_pose_world()
                obj = _live_world_aabb(self.object)
                if (self.held or observed is None or obj is None or not self._station(source['location'])
                        or np.linalg.norm(observed[0] - (obj[0] + obj[1]) / 2) > self.observation_tol
                        or abs(obj[1][2] - obj[0][2] - self.box_height) > self.surface_tol
                        or not self._upright()):
                    return self._fail_plan('suction_observation_or_station_unverified')
                surface, seated = tray, True
            elif self.arg == 'tray' and self.held.get('item') == self.object and self.held.get('in_base_tray'):
                source = self.calibration['tray_retrieve']
                box, tray_box = _live_world_aabb(self.object), _live_world_aabb(tray)
                if box is None or tray_box is None or not self._inside_on_surface(box, tray_box) or not self._upright():
                    return self._fail_plan('suction_load_not_seated_unverifiable')
                destination = next((profile for name, profile in self.calibration['workbenches'].items()
                                    if self._station(name)), None)
                if destination is None:
                    return self._fail_plan('suction_workbench_uncalibrated')
                surface, seated = destination['surface_prim'], False
            else:
                return self._fail_plan('suction_operation_unavailable')
            # Build both paths before motion. Missing waypoints never result in a partial transfer.
            if _live_world_aabb(surface) is None:
                raise ValueError('missing destination support')
            target, orientation = self._cartesian(destination['seat'])
            return [
                *self._waypoints(source['approach']),
                ('suction_attach', self._attach),
                *self._waypoints(source['lift'], attached=True),
                ('suction_verify_lift', self._with_load(self._lifted)),
                *self._waypoints(destination['approach'], attached=True),
                ('suction_contact_descent', self._with_load(self._contact_descent(target, orientation, surface))),
                ('suction_release', self._release_suction),
                *self._waypoints(destination['retreat']),
                ('suction_verify_surface', lambda: self._verify_resting(surface, seated=seated)),
            ]
        except (KeyError, TypeError, ValueError):
            return self._fail_plan('suction_calibration_invalid')
