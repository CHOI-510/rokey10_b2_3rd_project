"""Worker-tray depth placement with an optional calibrated base approach."""
import math

import numpy as np

from arm_link import ArmTask, _TABLE_CLEAR_Q, _live_world_aabb, _quat_to_rotm, _rotm_to_quat, q_mul, world_pose
from shop_config import load_common


def worker_tray_surface(nominal):
    for name in ('Tray1', 'Tray2'):
        box = _live_world_aabb(f'/World/{name}/Top')
        if box is None:
            continue
        lo, hi = box
        if lo[0] - 0.05 <= nominal[0] <= hi[0] + 0.05 and lo[1] - 0.05 <= nominal[1] <= hi[1] + 0.05:
            return (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])), float(hi[2])
    raise ValueError('worker_tray_not_found')


def oblique_goal(motion, base_pos, cam_path, tcp_path, surf, profile):
    """Original #114 camera pose solver, adapted so V2 closer tray stations stay in front of UR shoulder."""
    (x0, x1, y0, y1), z = surf
    camera, tcp = world_pose(cam_path), world_pose(tcp_path)
    if camera is None or tcp is None:
        raise ValueError('worker_tray_camera_pose_unavailable')
    cp, cq = camera
    tp, tq = tcp
    tool_r = _quat_to_rotm(tq)
    rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
    rel_r = tool_r.T @ _quat_to_rotm(cq)
    center_xy = np.array([(x0 + x1) / 2, (y0 + y1) / 2], float)
    back = np.append(np.asarray(base_pos[:2], float) - center_xy, 0.0)
    back /= max(1e-9, float(np.linalg.norm(back)))
    base_tilt = float(profile['tilt_deg'])
    cfg_dist = float(profile['distance_horizontal_m'])
    ur_pose = world_pose(getattr(motion, 'base', '')) if hasattr(motion, 'base') else None
    ur_xy = np.asarray(ur_pose[0][:2], float) if ur_pose is not None else np.asarray(base_pos[:2], float)
    ur_dist = float(np.linalg.norm(ur_xy - center_xy))
    lead_dist = min(cfg_dist, max(0.46, ur_dist - 0.15))
    dist_cands = []
    for d_ in (lead_dist, lead_dist - 0.08, cfg_dist, 0.55, 0.48):
        if d_ >= 0.42 and all(abs(d_ - prev) > 0.025 for prev in dist_cands):
            dist_cands.append(d_)
    for dist_h in dist_cands:
        aim_z = z + (0.03 if dist_h < 0.72 else 0.10)
        center = np.array([center_xy[0], center_xy[1], aim_z], float)
        for tilt in (base_tilt, base_tilt - 8, base_tilt + 8, base_tilt - 14, base_tilt + 16):
            t = math.radians(tilt)
            cam_pos = center + back * dist_h + np.array([0.0, 0.0, dist_h * math.tan(t)])
            zc = (cam_pos - center) / np.linalg.norm(cam_pos - center)
            xc = np.cross([0.0, 0.0, 1.0], zc)
            xc /= np.linalg.norm(xc)
            yc = np.cross(zc, xc)
            tool = np.column_stack((xc, yc, zc)) @ rel_r.T
            pos = cam_pos - tool @ rel_p
            quat = _rotm_to_quat(tool)
            if motion.can_reach(pos, quat):
                return pos, quat
    raise ValueError('tray_scan_pose_unreachable')


class WorkerTrayPlace(ArmTask):
    def __init__(self, *args, mobile=None, **kwargs):
        observations = load_common('manipulation/observation_profiles.yaml')
        self.profile = observations['profiles']['workbench_empty_slot']
        self.camera_path = f"{args[4]['prim']}/{observations['wrist']['prim_suffix']}"
        self._tray_scanner = None
        self.mobile = None
        super().__init__(*args, **kwargs)
        if mobile:
            from .worker_tray_base import WorkerTrayBase

            self.mobile = WorkerTrayBase(self, *mobile)

    def _plan(self):
        plan = super()._plan()
        if not getattr(self, 'target', None) or 'offset' not in self.target:
            return plan
        scan = [
            ('open_pre_scan', lambda: self.m.gripper(False)),
            ('tray_scan_clear', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
            ('tray_scan_home', lambda: self.m.goto_joints(np.deg2rad(self.profile['home_deg']))),
            ('tray_scan_pose', self._goto_tray_scan_pose),
            ('tray_scan', self._scan_worker_tray),
            ('tray_scan_return', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
        ]
        clear = lambda: self._goto_place(self._scan_clear_dz)
        for name, fn in plan:
            if name == 'above':
                scan.extend([('carry_pose', self._mobile_carry_pose), ('approach', self._mobile_approach),
                             ('above_clear', clear)])
            if name == 'home':
                scan.extend([('return_carry_pose', self._mobile_carry_pose), ('base_return', self._mobile_return)])
            scan.append((name, fn))
            if name == 'up':
                scan.append(('up_clear', clear))
        return scan

    @property
    def requires_manual_recovery(self):
        return self.mobile is not None and self.mobile.outstanding

    def _mobile_carry_pose(self):
        return self.m.goto_joints(self.mobile.joints) if getattr(self, '_far_slot', False) else 'done'

    def _mobile_approach(self):
        return self.mobile.step(True) if getattr(self, '_far_slot', False) else 'done'

    def _mobile_return(self):
        return self.mobile.step(False) if getattr(self, '_far_slot', False) else 'done'

    def close(self):
        if self.mobile is not None:
            self.mobile.close()
        if self._tray_scanner is not None:
            self._tray_scanner.close()
            self._tray_scanner = None

    def step(self, sim_now):
        self._mobile_sim_time = sim_now
        try:
            super().step(sim_now)
        except Exception as exc:
            print(f'[worker_tray] {self.cid}: {exc}', flush=True)
            self.done, self.ok, self.reason = True, False, 'worker_tray_place_unverifiable'
        if self.done:
            self.close()

    def _worker_tray_surface(self):
        return worker_tray_surface(self._rel(self.target['offset']))

    def _goto_tray_scan_pose(self):
        if not hasattr(self, '_tray_scan_goal'):
            self._tray_scan_goal = oblique_goal(
                self.m, self.base_p, self.camera_path, self.rcfg['tcp_prim'],
                self._worker_tray_surface(), self.profile)
        return self.m.goto(*self._tray_scan_goal)

    def _scan_worker_tray(self):
        """깊이 스캔 → 점유 격자 → 들고 있는 물품 발자국이 들어가는 가장 가까운 빈 자리 → self._scan_slot."""
        import worker_tray_layout as wtl
        from worker_tray_scan import TrayScanner
        if getattr(self, '_tray_scanner', None) is None:
            surf = self._worker_tray_surface()
            if surf is None:
                self.reason = 'worker_tray_not_found'
                return 'fail'
            self._tray_surface = surf
            cam_prim = self.camera_path
            self._tray_scanner = TrayScanner(cam_prim, world_pose)
        scanner = self._tray_scanner
        shot = scanner.poll()
        if scanner.error:
            self.reason = scanner.error
            return 'fail'
        if shot is None:
            return 'running'
        bounds, surface_z = self._tray_surface
        occupied, seen = wtl.occupancy_from_depth(
            shot['depth'], shot['camera_position'], shot['camera_rotation'], shot['fx'], shot['fy'],
            surface_z_m=surface_z, bounds=bounds)
        box = _live_world_aabb(self.held['item'])
        if box is None:
            self.reason = 'held_item_size_unknown'
            return 'fail'
        footprint = (float(box[1][0] - box[0][0]), float(box[1][1] - box[0][1]))
        nominal = self._rel(self.target['offset'])
        reach = float(self.profile['reach_m'])
        base_xy = (float(self.base_p[0]), float(self.base_p[1]))

        self._tray_scanner = None
        obstacle_h = float(self.profile['obstacle_max_h_m'])
        self._scan_clear_dz = max(float(self.arm['approach_height']), obstacle_h + 0.06)
        place_quat = self._nearest_sym_quat(q_mul(self.base_yaw, np.array([0., 1., 0., 0.])))
        tests = 0
        shift = np.zeros(3)

        def reachable(slot):
            nonlocal tests
            # Bound IK work on the simulation thread and leave the box seated.
            if tests == 8:
                return None
            tests += 1
            target = np.array([slot.x_m, slot.y_m, surface_z + self.target['above']
                               + self.held['toolbox_tcp_above_base']])
            return all(self.m.can_reach(target - shift + np.array([0., 0., dz]), place_quat)
                       for dz in (0.0, self._scan_clear_dz))

        slot = wtl.plan_slot(occupied, seen, footprint, bounds=bounds,
                             reference_xy=tuple(nominal[:2]), allow_rotate=False,
                             reach_xy=base_xy, reach_radius_m=reach, accept_slot=reachable)
        if slot is None and self.mobile is not None:
            tests = 0
            shift[:2] = self.mobile.delta
            slot = wtl.plan_slot(occupied, seen, footprint, bounds=bounds,
                                 reference_xy=tuple(nominal[:2]), allow_rotate=False,
                                 reach_xy=tuple(np.asarray(base_xy) + shift[:2]),
                                 reach_radius_m=reach, accept_slot=reachable)
            self._far_slot = slot is not None
        if slot is None:
            self.reason = 'worker_tray_no_reachable_slot' if tests else 'worker_tray_no_free_space'
            return 'fail'
        self._place_quat = place_quat
        self._scan_slot = slot
        print(f'[arm_link] [{self.rcfg.get("name")}] 접근 높이 +{self._scan_clear_dz:.2f} m (트레이 위 최고 물품 높이 {obstacle_h:.2f} m 기준)', flush=True)
        return 'done'

    def _apply_scan_slot(self, pos):
        """스캔으로 정한 자리가 있으면 놓을 xy 를 그 자리로 바꾼다 (높이는 그대로)."""
        slot = getattr(self, '_scan_slot', None)
        if slot is not None:
            pos[:] = slot.x_m, slot.y_m, self._tray_surface[1]
        return pos
