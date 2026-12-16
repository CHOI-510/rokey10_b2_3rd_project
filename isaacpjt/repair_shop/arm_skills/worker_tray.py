"""Stationary worker-tray placement adapted from #114 (c36e2c0)."""
import math

import numpy as np

from arm_link import ArmTask, _TABLE_CLEAR_Q, _live_world_aabb, _quat_to_rotm, _rotm_to_quat, world_pose
from shop_config import load_common


class WorkerTrayPlace(ArmTask):
    def __init__(self, *args, **kwargs):
        observations = load_common('manipulation/observation_profiles.yaml')
        self.profile = observations['profiles']['workbench_empty_slot']
        self.camera_path = f"{args[4]['prim']}/{observations['wrist']['prim_suffix']}"
        self._tray_scanner = None
        super().__init__(*args, **kwargs)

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
                scan.append(('above_clear', clear))
            scan.append((name, fn))
            if name == 'up':
                scan.append(('up_clear', clear))
        return scan

    def close(self):
        if self._tray_scanner is not None:
            self._tray_scanner.close()
            self._tray_scanner = None

    def step(self, sim_now):
        try:
            super().step(sim_now)
        except Exception as exc:
            print(f'[worker_tray] {self.cid}: {exc}', flush=True)
            self.done, self.ok, self.reason = True, False, 'worker_tray_place_unverifiable'
        if self.done:
            self.close()

    _TRAY_NAMES = ('Tray1', 'Tray2')

    def _worker_tray_surface(self):
        """기본 놓을 곳(place_targets.tray)이 속한 작업자 트레이의 (bounds, 윗면 z). 못 찾으면 None."""
        nominal = self._rel(self.target['offset'])
        for name in self._TRAY_NAMES:
            box = _live_world_aabb(f'/World/{name}/Top')
            if box is None:
                continue
            lo, hi = box
            if lo[0] - 0.05 <= nominal[0] <= hi[0] + 0.05 and lo[1] - 0.05 <= nominal[1] <= hi[1] + 0.05:
                return (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])), float(hi[2])
        return None

    def _goto_tray_scan_pose(self):
        """카메라가 트레이 중심을 사선으로 내려다보는 TCP 자세로 이동 (도달 불가면 각도를 바꿔 시도). 목표는 처음 한 번만 계산한다."""
        goal = getattr(self, '_tray_scan_goal', None)
        if goal is None:
            surf = self._worker_tray_surface()
            if surf is None:
                self.reason = 'worker_tray_not_found'
                return 'fail'
            (x0, x1, y0, y1), z = surf
            cam_path = self.camera_path
            cp, cq = world_pose(cam_path)
            tp, tq = world_pose(self.rcfg['tcp_prim'])
            tool_r = _quat_to_rotm(tq)
            rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
            rel_r = tool_r.T @ _quat_to_rotm(cq)
            center = np.array([(x0 + x1) / 2, (y0 + y1) / 2, z + 0.10])
            back = np.append(np.asarray(self.base_p[:2], float) - center[:2], 0.0)
            back /= max(1e-9, float(np.linalg.norm(back)))
            base_tilt = float(self.profile['tilt_deg'])
            dist_h = float(self.profile['distance_horizontal_m'])
            for tilt in (base_tilt, base_tilt + 10, base_tilt - 10, base_tilt + 20):
                t = math.radians(tilt)
                cam_pos = center + back * dist_h + np.array([0.0, 0.0, dist_h * math.tan(t)])
                zc = (cam_pos - center) / np.linalg.norm(cam_pos - center)
                xc = np.cross([0.0, 0.0, 1.0], zc)
                xc /= np.linalg.norm(xc)
                yc = np.cross(zc, xc)
                tool = np.column_stack((xc, yc, zc)) @ rel_r.T
                pos = cam_pos - tool @ rel_p
                quat = _rotm_to_quat(tool)
                if self.m.can_reach(pos, quat):
                    goal = (pos, quat)
                    print(f'[arm_link] [{self.rcfg.get("name")}] 트레이 스캔 자세: 시선 {tilt:.0f}° 사선 · 카메라 {np.round(cam_pos, 3).tolist()}', flush=True)
                    break
            if goal is None:
                self.reason = 'tray_scan_pose_unreachable'
                return 'fail'
            self._tray_scan_goal = goal
        return self.m.goto(*goal)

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

        def plan(radius):
            return wtl.plan_slot(occupied, seen, footprint, bounds=bounds, reference_xy=(float(nominal[0]), float(nominal[1])),
                                 allow_rotate=False, reach_xy=base_xy, reach_radius_m=radius)
        slot = plan(reach)
        self._tray_scanner = None
        if slot is None:
            self.reason = 'worker_tray_no_free_space'
            return 'fail'
        self._scan_slot = slot
        # 들고 가는 물품 바닥이 트레이 위에 있을 수 있는 가장 높은 물품(_TRAY_MAX_OBSTACLE_H)보다 높게 이동한 뒤 수직으로 내린다
        obstacle_h = float(self.profile['obstacle_max_h_m'])
        self._scan_clear_dz = max(float(self.arm['approach_height']), obstacle_h + 0.06)
        print(f'[arm_link] [{self.rcfg.get("name")}] 접근 높이 +{self._scan_clear_dz:.2f} m (트레이 위 최고 물품 높이 {obstacle_h:.2f} m 기준)', flush=True)
        return 'done'

    def _apply_scan_slot(self, pos):
        """스캔으로 정한 자리가 있으면 놓을 xy 를 그 자리로 바꾼다 (높이는 그대로)."""
        slot = getattr(self, '_scan_slot', None)
        if slot is not None:
            pos[0], pos[1] = slot.x_m, slot.y_m
        return pos

