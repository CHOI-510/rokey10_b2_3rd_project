"""로봇 트레이 spare 홈의 진열 품목 → 작업자 트레이 (CV 로 위치를 재고, 하나씩 올려둠).

RetailPick 이 끝난 뒤 held = {item, item_rb, item_id, in_base_tray=True, ...} 인 상태에서 시작한다.
기존 ArmTask 'place tray' 는 공구상자용 재파지라 키가 큰 병을 못 다룬다 → 병 · 캐니스터용으로 같은 계약(held 를 비우고 작업자 트레이에 둠)을 따로 구현했다.

관측 계약 (CV 전용, 정답 좌표를 쓰지 않는다)
  1. 작업이 카메라가 홈을 내려다보는 자세를 잡고 `task.obs_request = {'name': 'tray_slot', ...}` 를 내건다.
  2. 구동 쪽(시험 스크립트 · 관제 비전 노드)이 촬영해 `task.obs_result = {'center_xy', 'yaw_long', 'top_z'}` 를 넣는다 (retail_plan.fit_tray_item 이 만드는 형식).
  3. 작업이 그 값으로 위에서 재파지 → 작업자 트레이로 운반 → 놓기 → 홈 복귀.

작업자 트레이 prim 은 관제 작업장(workplaces.<workplace>.tray)에 대응하는 `task.tray_prim` 으로 명시적으로 받는다.
Tray1/Tray2 를 이름으로 찾아 고르지 않는다. PR #114 (작업자 트레이 스캔 + 빈 자리) 연결점:
`task.slot_provider(tray_box) -> (x, y) | None`. 병합 뒤 그 쪽 함수를 넣으면 되고, 없으면 설정
worker_tray.slot_offsets_left_m 의 순번 위치(기본 중앙)를 쓴다.
"""
import math
import time

import numpy as np

from . import retail_plan as rp
from arm_link import (_BASE_TRAY_VIA_Q, _TABLE_CLEAR_Q, HomeTimer, _live_world_aabb, _quat_to_rotm, _rotm_to_quat, q_inv, q_mul, q_rot,
                      resolve_rigid_body_path, robot_base_path, world_pose, yaw_quat)
from .retail_runtime import RetailPick, pad_center, pad_geometry, rubber_cap_m
from shop_config import load_common, load_motion
from toolbox_grasp.runtime import finish, log
import worker_tray_layout as wtl


def occupancy_from_camera(depth, fx, fy, cam_pos, cam_rot_cv, *, tray_bounds, surface_z,
                          cx=None, cy=None, min_height_m=0.02):
    """손목 D455 깊이 영상으로부터 작업자 트레이 점유 격자(occupied, seen)를 계산한다."""
    occ, seen = wtl.occupancy_from_depth(
        depth, cam_pos, cam_rot_cv, fx, fy,
        surface_z_m=float(surface_z),
        bounds=tuple(float(v) for v in tray_bounds),
        min_height_m=float(min_height_m),
        cx=cx, cy=cy,
    )
    return {'occupied': occ, 'seen': seen}


def plan_worker_tray_slot_from_occupancy(occupied, seen, *, tray_bounds, footprint_xy,
                                         reference_xy, reach_xy, reach_radius_m,
                                         gap_m=None, accept_slot=None):
    """PR #114 worker_tray_layout.plan_slot 으로 로봇 쪽 기준점(reference_xy)에 가장 가까운 빈 자리를 찾는다."""
    if gap_m is None:
        m_wt = (load_motion().get('worker_tray') or {})
        gap_m = float(m_wt.get('item_gap_m', wtl.ITEM_GAP_M))
    return wtl.plan_slot(
        occupied, seen,
        (float(footprint_xy[0]), float(footprint_xy[1])),
        bounds=tuple(float(v) for v in tray_bounds),
        gap_m=float(gap_m),
        reference_xy=(float(reference_xy[0]), float(reference_xy[1])),
        allow_rotate=False,
        reach_xy=(float(reach_xy[0]), float(reach_xy[1])),
        reach_radius_m=float(reach_radius_m),
        accept_slot=accept_slot,
    )


class RetailTrayPlace(RetailPick):
    """로봇 트레이 spare 홈 품목 한 개를 작업자 트레이에 올린다."""

    def __init__(self, *args, tray_prim=None, slot_provider=None, cam_path=None, **kwargs):
        self.cam_path = cam_path
        self.tray_prim = tray_prim
        self.obs_request = None
        self.obs_result = None
        self.slot_provider = slot_provider
        self.place_info = {}
        super().__init__(*args, **kwargs)

    def _execute(self):
        yield from place_sequence(self)


class RetailReplayPlace(RetailTrayPlace):
    """Drive the original depth fit from the common render-product scanner.

    main(system-v2) 의 guarded retail replay가 쓰는 진입점이다. 시험 스크립트의
    RetailTrayPlace 와 달리 관측 결과를 공용 TrayScanner 로 채운다.
    """

    scanner = None

    def step(self, sim_now):
        super().step(sim_now)
        if self.done or not self.obs_request or self.obs_result is not None:
            return
        from worker_tray_scan import TrayScanner
        from .retail_scan import depth_world_points

        if self.scanner is None:
            self.scanner = TrayScanner(self.cam_path, world_pose)
        image = self.scanner.poll()
        if image is None:
            if self.scanner.error:
                self.scanner = None
                self.obs_result = {}
            return
        self.scanner = None
        depth = image['depth']
        req = self.obs_request
        if req.get('name') == 'worker_tray_scan':
            try:
                self.obs_result = occupancy_from_camera(
                    depth, image['fx'], image['fy'],
                    image['camera_position'], image['camera_rotation'],
                    tray_bounds=req['tray_bounds'],
                    surface_z=req['surface_z'],
                    min_height_m=req.get('min_height_m', 0.02),
                )
            except ValueError:
                self.obs_result = {}
            return
        # TrayScanner returns OpenCV camera_rotation (+Z forward, +Y down), whereas depth_world_points expects USD (-Z forward, +Y up)
        cam_rot_usd = np.asarray(image['camera_rotation'], float) @ np.diag([1.0, -1.0, -1.0])
        points = depth_world_points(
            depth, image['fx'], image['fy'], (depth.shape[1] - 1) / 2.0, (depth.shape[0] - 1) / 2.0,
            cam_rot_usd, image['camera_position'])
        try:
            self.obs_result = rp.fit_tray_item(
                points, req['surface_z'], req['region_center_xy'], req['region_half_xy'],
                min_height_m=req.get('min_height_m', 0.02))
        except ValueError:
            self.obs_result = {}

    def close(self):
        if self.scanner is not None:
            self.scanner.close()
            self.scanner = None
        super().close()


def place_sequence(task):
    cfg_r = task.cfg_retail
    g = cfg_r['grasp']
    wt = cfg_r.get('worker_tray', {})
    motion, rcfg, stage = task.m, task.rcfg, task.stage
    rprim = rcfg['prim']
    held = task.held
    if not held.get('item') or not held.get('in_base_tray'):
        finish('not_holding_in_base_tray')
    item_id = held.get('item_id')
    item_path, rb_item = held['item'], held['item_rb']
    task.item_path = item_path
    L, W, H = rp.item_dims(item_id)
    slot_name = g['slot']
    slot_p, slot_q = world_pose(rcfg['base_tray_slots'][slot_name])
    Rs = _quat_to_rotm(slot_q)
    from coop import robot_hardware as _rh
    lay = _rh.TRAY_LAYOUTS['gripper'][slot_name]
    slot_half = (0.5 * abs(lay[1] - lay[0]), 0.5 * abs(lay[3] - lay[2]))
    slot_depth = float(lay[4])
    sp = np.array(slot_p, float)
    surface_z = float(sp[2])
    task._subscribe_contacts()
    task._subscribe_collisions(item_path)
    CF, sim_t = task.contacts, task.sim_t

    _w_obj = getattr(task, 'world', None)
    _live = bool((getattr(task, 'cfg', {}) or {}).get('_live_timing', False))
    _dt_tick = float((_w_obj.get_rendering_dt() if _live else _w_obj.get_physics_dt()) or (1.0 / 60.0)) if _w_obj is not None else (1.0 / 60.0)

    def frames(count=1):
        n_steps = 1 if count <= 1 else max(2, int(round((count / 240.0) / max(1e-4, _dt_tick))))
        for _ in range(n_steps):
            yield

    def run(name, fn, timeout):
        timer = HomeTimer(sim_t[0], time.monotonic(), timeout)
        while timer.remaining(sim_t[0], time.monotonic()) > 0:
            if task.collisions:
                finish(f'collision: {task.collisions[0]} (단계 {name})')
            status = fn()
            if status != 'running':
                return status == 'done'
            yield
        log(f'{name} timed out')
        return False

    def item_state():
        p, q = world_pose(rb_item)
        R = _quat_to_rotm(q)
        return np.array(p, float), math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))

    if not (yield from run('open', lambda: motion.gripper(False), 10)):
        finish('gripper_open_failed')

    # ── 그리퍼 기하 (RetailPick 과 같은 방법) ──
    gl, gr = pad_geometry(stage, rprim, 'left'), pad_geometry(stage, rprim, 'right')
    pl, pr = pad_center(gl), pad_center(gr)
    open_width = float(np.linalg.norm(pr - pl)) - 0.5 * (gl['L_in'] + gr['L_in']) - 2 * rubber_cap_m(getattr(task, 'cfg', {}))
    pad_half = 0.5 * max(gl['L_tip'], gr['L_tip'])
    p_tcp, q_tcp = world_pose(rcfg['tcp_prim'])
    R_tcp = _quat_to_rotm(q_tcp)
    close_l = R_tcp.T @ (pr - pl)
    close_l /= np.linalg.norm(close_l)
    pg = np.array((world_pose(f'{rprim}/gripper_robotiq_140_base_link') or world_pose(f'{rprim}/gripper_robotiq_base_link'))[0])
    app_l = R_tcp.T @ (np.array(p_tcp) - pg)
    app_l -= np.dot(app_l, close_l) * close_l
    app_l /= np.linalg.norm(app_l)
    mid_open = R_tcp.T @ (0.5 * (pl + pr) - np.array(p_tcp))
    B_t = np.column_stack([app_l, close_l, np.cross(app_l, close_l)])
    ZDOWN = np.array([0.0, 0.0, -1.0])

    def hand_pose(P_mid, closing_yaw, mid_l):
        """손이 수직 아래를 향하고 닫힘축이 closing_yaw(월드)인 TCP 자세. P_mid = 닫힌 패드 중심."""
        c_w = np.array([math.cos(closing_yaw), math.sin(closing_yaw), 0.0])
        q = _rotm_to_quat(np.column_stack([ZDOWN, c_w, np.cross(ZDOWN, c_w)]) @ B_t.T)
        return np.asarray(P_mid, float) - _quat_to_rotm(q) @ mid_l, q

    bp, bq = world_pose(robot_base_path(rcfg))
    base_yaw = float(2 * math.atan2(yaw_quat(bq)[3], yaw_quat(bq)[0]))
    fwd = np.array([math.cos(base_yaw), math.sin(base_yaw)])
    left = np.array([-fwd[1], fwd[0]])

    # ── 0) 작업자 트레이 확인 및 빈 자리 깊이 스캔 (PR #114 연동 · 빈 손일 때 촬영) ──
    cam_path = task.cam_path
    tray_prim = task.tray_prim
    if not isinstance(tray_prim, str) or not tray_prim.startswith('/World/'):
        finish('worker_tray_prim_not_given')
    tray_box = _live_world_aabb(tray_prim)
    if tray_box is None:
        finish('worker_tray_not_found')
    tray_name = tray_prim.rstrip('/').split('/')[-2] if tray_prim.endswith('/Top') else tray_prim.rstrip('/').split('/')[-1]
    tray_bounds = (float(tray_box[0][0]), float(tray_box[1][0]), float(tray_box[0][1]), float(tray_box[1][1]))
    tray_top = float(tray_box[1][2])
    offs = wt.get('slot_offsets_left_m', [0.0])
    idx = int(held.get('worker_tray_index', 0)) % len(offs)
    ctr = 0.5 * (np.asarray(tray_box[0][:2]) + np.asarray(tray_box[1][:2]))
    half_xy = 0.5 * (np.asarray(tray_box[1][:2]) - np.asarray(tray_box[0][:2]))
    half_fwd = float(abs(fwd[0]) * half_xy[0] + abs(fwd[1]) * half_xy[1])
    inset = max(float(wt.get('near_edge_inset_m', 0.16)), 0.5 * max(L, W) + 0.06)
    near_off = max(0.0, half_fwd - inset)
    default_near_xy = ctr - fwd * near_off + left * float(offs[idx])
    place_cy = base_yaw + math.pi / 2
    rel_gap = float(wt.get('release_gap_m', 0.0))

    scanned_slot_xy = None
    scan_enabled = (task.slot_provider is None
                    and bool((getattr(task, 'cfg', {}) or {}).get('arm', {}).get('tray_scan', True))
                    and bool(wt.get('scan_enabled', True)))
    if scan_enabled:
        from arm_skills.worker_tray import oblique_goal
        scan_profile = load_common('manipulation/observation_profiles.yaml')['profiles']['workbench_empty_slot']
        scan_home_q = np.deg2rad(scan_profile['home_deg'])
        if not (yield from run('tray_scan_home', lambda: motion.goto_joints(scan_home_q), 35)):
            finish('tray_scan_home_failed')
        try:
            scan_pos, scan_quat = oblique_goal(
                motion, bp, cam_path, rcfg['tcp_prim'], (tray_bounds, tray_top), scan_profile)
        except ValueError as exc:
            finish(str(exc))
        scan_q = motion.solve_ik(scan_pos, scan_quat) if hasattr(motion, 'solve_ik') else None
        scan_move_fn = (lambda: motion.goto_joints(scan_q)) if scan_q is not None else (lambda: motion.goto(scan_pos, scan_quat))
        if not (yield from run('tray_scan_pose', scan_move_fn, 30)):
            finish('tray_scan_pose_failed')
        yield from frames(8)
        task.obs_result = None
        task.obs_request = {
            'name': 'worker_tray_scan',
            'tray_bounds': list(tray_bounds),
            'surface_z': tray_top,
            'min_height_m': 0.02,
        }
        t_scan_wait = sim_t[0]
        while task.obs_result is None and sim_t[0] - t_scan_wait < 20.0:
            yield
        scan_obs, task.obs_request = task.obs_result, None
        if not scan_obs or 'occupied' not in scan_obs:
            finish('worker_tray_scan_failed')
        occ_grid, seen_grid = scan_obs['occupied'], scan_obs['seen']
        # 놓을 때 손 닫힘축은 로봇 좌우(left)이므로 닫힘 방향에 손가락 열림 여유(+3 cm)를 더한 월드 발자국 사용
        narrow_with_fingers = min(L, W) + 0.03
        long_axis = max(L, W)
        placed_fp_xy = ((narrow_with_fingers, long_axis) if abs(fwd[1]) >= abs(fwd[0])
                        else (long_axis, narrow_with_fingers))
        est_grasp_h = min(max(float(g['height_frac']) * H, H - float(wt.get('max_item_above_pad_mid_m', 0.06))), H - 0.02)
        above_m_cfg = float(wt.get('above_m', 0.22))
        ik_checks = [0]

        def _slot_reachable(cand):
            if ik_checks[0] >= 12:
                return None
            ik_checks[0] += 1
            pa, qa = hand_pose(np.array([cand.x_m, cand.y_m, tray_top + est_grasp_h + above_m_cfg]), place_cy, mid_open)
            pd, qd = hand_pose(np.array([cand.x_m, cand.y_m, tray_top + est_grasp_h + rel_gap]), place_cy, mid_open)
            return motion.can_reach(pa, qa) and motion.can_reach(pd, qd)

        planned_slot = plan_worker_tray_slot_from_occupancy(
            occ_grid, seen_grid,
            tray_bounds=tray_bounds,
            footprint_xy=placed_fp_xy,
            reference_xy=default_near_xy,
            reach_xy=(float(bp[0]), float(bp[1])),
            reach_radius_m=float(scan_profile.get('reach_m', 1.15)),
            accept_slot=_slot_reachable,
        )
        if planned_slot is None:
            finish('worker_tray_no_reachable_slot' if ik_checks[0] else 'worker_tray_no_free_space')
        scanned_slot_xy = np.array([planned_slot.x_m, planned_slot.y_m], float)
        task.place_info['worker_tray_scan'] = {
            'ok': True,
            'slot_xy': scanned_slot_xy.tolist(),
            'default_near_xy': default_near_xy.tolist(),
            'occupied_cells': int(occ_grid.sum()),
            'seen_cells': int(seen_grid.sum()),
            'total_cells': int(occ_grid.size),
        }
        log(f'작업자 트레이 깊이 스캔: 점유 {int(occ_grid.sum())}칸 · 관측 {int(seen_grid.sum())}/{int(occ_grid.size)}칸 → 빈 자리 {np.round(scanned_slot_xy, 3).tolist()} (기준 {np.round(default_near_xy, 3).tolist()})')
        if not (yield from run('tray_scan_return', lambda: motion.goto_joints(_TABLE_CLEAR_Q), 30)):
            finish('tray_scan_return_failed')

    # ── 1) 홈을 내려다보는 자세 → CV 관측 (0단계 팔 이동 후 현재 TCP·슬롯 자세를 다시 읽는다) ──
    sp_live, sq_live = world_pose(rcfg['base_tray_slots'][slot_name])
    sp = np.asarray(sp_live, float)
    Rs = _quat_to_rotm(sq_live)
    surface_z = float(sp[2])
    p_tcp_now, q_tcp_now = world_pose(rcfg['tcp_prim'])
    cp0, cq0 = world_pose(cam_path)
    R_t0 = _quat_to_rotm(q_tcp_now)
    rel_p = R_t0.T @ (np.asarray(cp0) - np.asarray(p_tcp_now))
    rel_r = R_t0.T @ _quat_to_rotm(cq0)
    cam_h = float(wt.get('observe_cam_height_m', 0.62))                    # 홈 바닥 위 카메라 높이
    R_cam = np.column_stack((fwd.tolist() + [0.0], left.tolist() + [0.0], [0.0, 0.0, 1.0]))     # 시선(-Z) = 아래, 영상 위쪽 = 왼쪽
    cam_pos = np.array([sp[0], sp[1], surface_z + cam_h])
    R_tcp_obs = R_cam @ rel_r.T
    tcp_obs_pos = cam_pos - R_tcp_obs @ rel_p
    tcp_obs_q = _rotm_to_quat(R_tcp_obs)
    if not motion.can_reach(tcp_obs_pos, tcp_obs_q):
        finish('tray_observe_pose_unreachable')
    if not (yield from run('tray_via', lambda: motion.goto_joints(_BASE_TRAY_VIA_Q), 30)):
        finish('tray_via_failed')
    if not (yield from run('tray_observe', lambda: motion.goto(tcp_obs_pos, tcp_obs_q), 30)):
        finish('tray_observe_failed')
    yield from frames(8)
    task.obs_result = None
    half_w = np.abs(Rs[:2, 0]) * slot_half[0] + np.abs(Rs[:2, 1]) * slot_half[1]
    task.obs_request = {'name': 'tray_slot', 'surface_z': surface_z, 'region_center_xy': sp[:2].tolist(),
                        'region_half_xy': [float(half_w[0]) + 0.01, float(half_w[1]) + 0.01],
                        'min_height_m': slot_depth + 0.015}
    t_wait = sim_t[0]
    while task.obs_result is None and sim_t[0] - t_wait < 20.0:
        yield
    obs, task.obs_request = task.obs_result, None
    if not obs:
        finish('tray_item_not_detected')
    c_xy = np.asarray(obs['center_xy'], float)
    yaw_long = float(obs['yaw_long'])
    top_cv = float(obs['top_z'])
    log(f'트레이 CV: 중심 {np.round(c_xy, 3).tolist()} · 긴변 yaw {math.degrees(yaw_long):.0f}° · 윗면 z {top_cv:.3f} (홈 바닥 {surface_z:.3f}, 높이 {top_cv - surface_z:.3f})')
    task.place_info['tray_cv'] = {'center_xy': c_xy.tolist(), 'yaw_long_deg': math.degrees(yaw_long), 'top_z': top_cv}
    if abs((top_cv - surface_z) - H) > 0.08:
        finish(f'tray_cv_height_mismatch ({top_cv - surface_z:.3f} vs {H:.3f})')
    width_ok = min(L, W) + 2 * float(g['open_margin_m']) <= open_width
    if not width_ok:
        finish('item_wider_than_gripper_opening')

    # ── 2) 위에서 재파지 (닫힘축 = 긴 변에 수직) ──
    close_yaw = (yaw_long + math.pi / 2) % math.pi
    tcp_to_base = float(np.dot(np.array(p_tcp) - pg, R_tcp @ app_l))                      # TCP 에서 그리퍼 몸통 원점까지 (접근축 반대 방향)
    top_over = float(wt.get('max_item_above_pad_mid_m', 0.06))                           # 위에서 내려올 때 품목 윗면이 패드 중심보다 이 이상 솟으면 손바닥에 닿는다 (실측: 0.103 m 에서 충돌)
    grasp_h = max(float(g['height_frac']) * H, H - top_over)
    grasp_h = min(grasp_h, H - 0.02)
    log(f'재파지 높이 {grasp_h:.3f} m (TCP→그리퍼 몸통 {tcp_to_base:.3f} m, 품목 높이 {H:.3f} m)')
    P_grasp = np.array([c_xy[0], c_xy[1], surface_z + grasp_h])
    above_dz = (H - grasp_h) + pad_half + 0.04
    pose = None
    for cy_ in (close_yaw, close_yaw + math.pi):
        pos_a, q_a = hand_pose(P_grasp + [0, 0, above_dz], cy_, mid_open)
        pos_g, q_g = hand_pose(P_grasp, cy_, mid_open)
        if motion.can_reach(pos_a, q_a) and motion.can_reach(pos_g, q_g):
            pose = (cy_, pos_a, q_a, pos_g, q_g)
            break
    if pose is None:
        finish('tray_regrasp_unreachable')
    cy_, pos_a, q_a, pos_g, q_g = pose
    for name, (pp, qq) in (('regrasp_above', (pos_a, q_a)), ('regrasp_down', (pos_g, q_g))):
        if not (yield from run(name, lambda pp=pp, qq=qq: motion.goto(pp, qq), 30)):
            finish(f'{name}_failed')
    p_before, _ = item_state()
    both = [0]

    def clamp_fn():
        lf = sum(v for k, v in CF['f'].items() if k.startswith('Lpad:'))
        rf = sum(v for k, v in CF['f'].items() if k.startswith('Rpad:'))
        both[0] = both[0] + 1 if lf > g['clamp_force_n'] and rf > g['clamp_force_n'] else 0
        if both[0] >= 2:
            cur = motion._positions(motion.finger).astype(float).copy()
            sgn_ = 1.0 if float(motion.closed[0] - motion.opened[0]) >= 0 else -1.0
            hold_ = float(cur[0]) + sgn_ * float(g.get('squeeze_rad', 0.0))
            motion.grip_hold = hold_
            ratio_ = (hold_ - float(motion.opened[0])) / max(1e-6, float(motion.closed[0] - motion.opened[0]))
            motion._finger_direct(motion.opened + ratio_ * (motion.closed - motion.opened))
            motion._gripping = True
            log(f'재파지 닫힘 정지: 접촉력 {lf:.1f}/{rf:.1f} N')
            return 'done'
        r_ = motion.gripper(True)
        return 'fail' if r_ == 'done' else r_

    if not (yield from run('regrasp_clamp', clamp_fn, 10)):
        finish('regrasp_clamp_failed')
    yield from frames(15)
    motion._gripping = True
    pl2, pr2 = pad_center(gl), pad_center(gr)
    p_t, q_t = world_pose(rcfg['tcp_prim'])
    mid_closed = _quat_to_rotm(q_t).T @ (0.5 * (pl2 + pr2) - np.array(p_t))
    lift_dz = float(wt.get('lift_m', 0.30))
    pos_l, q_l = hand_pose(P_grasp + [0, 0, lift_dz], cy_, mid_closed)
    if not (yield from run('regrasp_lift', lambda: motion.goto(pos_l, q_l), 20)):
        finish('regrasp_lift_failed')
    yield from frames(15)
    p_after, tilt = item_state()
    log(f'재파지 들기: 상승 {p_after[2] - p_before[2]:.3f} m · 기울기 {tilt:.1f}°')
    if p_after[2] - p_before[2] < 0.5 * lift_dz:
        finish('regrasp_lift_failed_item_slipped')
    origin_above_floor = max(0.0, float(p_before[2] - surface_z))
    pad_mid_after = 0.5 * (pad_center(gl) + pad_center(gr))
    live_grasp_h = float(np.clip(pad_mid_after[2] - (float(p_after[2]) - origin_above_floor), grasp_h - 0.04, grasp_h + 0.04))
    log(f'실측 패드-바닥 높이 {live_grasp_h:.3f} m (계획 {grasp_h:.3f} m, 원점오프셋 {origin_above_floor:.3f} m)')
    held['in_base_tray'] = False

    # ── 3) 작업자 트레이 위치 (slot_provider 오버라이드 → PR #114 깊이 스캔 결과 → 근접 가장자리 기본값) ──
    slot_xy = None
    if task.slot_provider is not None:
        slot_xy = task.slot_provider(tray_box)
    if slot_xy is None and scanned_slot_xy is not None:
        slot_xy = scanned_slot_xy
    if slot_xy is None:
        slot_xy = default_near_xy
    slot_xy = np.asarray(slot_xy, float)
    log(f'작업자 트레이 {tray_name} 윗면 z {tray_top:.3f} · 놓을 자리 {np.round(slot_xy, 3).tolist()}')
    task.place_info['worker_tray'] = {'name': tray_name, 'prim': tray_prim, 'top_z': tray_top, 'xy': slot_xy.tolist()}
    P_place = np.array([slot_xy[0], slot_xy[1], tray_top + live_grasp_h + rel_gap - 0.004])
    pos_pa, q_pa = hand_pose(np.array([slot_xy[0], slot_xy[1], tray_top + live_grasp_h + float(wt.get('above_m', 0.22))]), place_cy, mid_closed)
    pos_pd, q_pd = hand_pose(P_place, place_cy, mid_closed)
    if not (motion.can_reach(pos_pa, q_pa) and motion.can_reach(pos_pd, q_pd)):
        finish('worker_tray_unreachable')

    # ── 4) 운반: 들어올린 채 기존 경유 자세로 팔을 돌려 작업자 트레이 위로 ──
    log(f'{item_id}: 운반 시작 (작업자 트레이 위로)')
    if not (yield from run('carry_via', lambda: motion.goto_joints(_BASE_TRAY_VIA_Q), 30)):
        finish('carry_via_failed')
    if not (yield from run('carry_clear', lambda: motion.goto_joints(_TABLE_CLEAR_Q), 30)):
        finish('carry_clear_failed')
    log(f'{item_id}: place_above 시작')
    if not (yield from run('place_above', lambda: motion.goto(pos_pa, q_pa), 30)):
        finish('place_above_failed')
    log(f'{item_id}: place_down 시작 (바닥 접촉 안착)')

    def place_down_touch():
        p_now, _ = item_state()
        bottom_z = float(p_now[2]) - origin_above_floor
        if bottom_z <= tray_top + rel_gap + 0.002:
            motion._plan_to(motion._positions(motion.arm))
            motion._seg = None
            log(f'{item_id}: 테이블 바닥 접촉 감지 (바닥 z={bottom_z:.4f}, 테이블 {tray_top:.4f})')
            return 'done'
        return motion.goto(pos_pd, q_pd, cart_speed=getattr(motion, 'touchdown_cart_speed', None))

    if not (yield from run('place_down', place_down_touch, 30)):
        finish('place_down_failed')
    yield from frames(25)
    log(f'{item_id}: release 시작')
    if not (yield from run('release', lambda: motion.gripper(False), 10)):
        finish('release_failed')
    motion._gripping = False
    held.clear()
    yield from frames(30)
    p_rel, q_rel = world_pose(rcfg['tcp_prim'])
    if not (yield from run('place_up', lambda: motion.goto(np.array(p_rel, float) + np.array([0, 0, 0.25]), np.array(q_rel, float)), 20)):
        finish('place_up_failed')
    yield from frames(24)

    # ── 5) 안착 확인 + 홈 복귀 ──
    pf, tilt = item_state()
    box = _live_world_aabb(tray_prim)
    on_tray = (box is not None and box[0][0] - 0.02 <= pf[0] <= box[1][0] + 0.02 and box[0][1] - 0.02 <= pf[1] <= box[1][1] + 0.02
               and abs(pf[2] - tray_top) < 0.08 and tilt < 15.0)
    log(f'{item_id}: 작업자 트레이 안착 {"OK" if on_tray else "실패"} · 위치 {np.round(pf, 3).tolist()} 기울기 {tilt:.1f}°')
    task.place_info['final'] = {'item': pf.tolist(), 'tilt_deg': tilt, 'on_worker_tray': bool(on_tray)}
    if not on_tray:
        finish('place_not_on_worker_tray')
    q_end = np.array(motion._positions(motion.arm), float)
    from arm_motion import _HOME
    home_eq = rp.best_home(_HOME, q_end, motion.limits[motion.arm])
    ok_home, trav = rp.joint_path_report([q_end, home_eq], float(g['max_joint_travel_deg']))
    log(f'홈 복귀 관절 이동량 {np.round(trav, 0).tolist()}° (한도 {g["max_joint_travel_deg"]}°)')
    if not ok_home:
        finish('home_path_too_long')
    if not (yield from run('home', lambda: motion.goto_joints(home_eq), 40)):
        finish('home_failed')
