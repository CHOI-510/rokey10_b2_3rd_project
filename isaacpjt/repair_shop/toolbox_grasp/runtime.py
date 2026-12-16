"""Frame-driven extraction of PR #106's top-down body grasp and tray insertion."""

import math
import time
from types import SimpleNamespace

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from arm_link import (
    ArmTask, HomeTimer, _stage, _TABLE_CLEAR_Q, _mesh_center_and_z_bounds_world, _quat_to_rotm,
    _rotm_to_quat, q_inv, q_mul, q_rot, resolve_rigid_body_path, robot_base_path,
    world_pose, yaw_quat,
)


class GraspFailed(Exception):
    pass


def finish(reason):
    raise GraspFailed(reason)


def log(message):
    print(f'[toolbox] {message}', flush=True)


def sequence(task, store_xy):
    motion, rcfg, stage = task.m, task.rcfg, task.stage
    rprim = RP = rcfg['prim']
    item_prim = task.item_path
    rb_item = resolve_rigid_body_path(item_prim)
    slots, slot_name = rcfg.get('base_tray_slots', {}), task.arg
    if not slots.get(slot_name) or world_pose(slots[slot_name]) is None:
        finish('dedicated_slot_missing')
    p0_item, _ = world_pose(rb_item)
    p0_item = np.array(p0_item)
    down_q = task.quat
    fwd = q_rot(task.base_yaw, np.array([1., 0., 0.]))[:2]
    table_z_guess = task._surface_below(task.cv_world[2])
    args = SimpleNamespace(current_scene=True, body_grasp=True, body_grip_depth=.05, hook_frac=.40,
                           td_up=.005, td_dz=.023, elbow_up=True, lift=.12, td_squeeze=0.,
                           carry_z=.40, carry_speed=1.2, carry_blend_m=.06,
                           occupied=None, occ_bias=.005, no_slot_track=False,
                           timeout=math.inf, search_mm=6.)
    result = {'stages': {}}
    CF = task.contacts
    sim_t = task.sim_t

    def frames(count=1):
        for _ in range(count):
            yield

    def run(name, fn, timeout):
        timer = HomeTimer(sim_t[0], time.monotonic(), timeout)
        while timer.remaining(sim_t[0], time.monotonic()) > 0:
            status = fn()
            if status != 'running':
                return status == 'done'
            yield
        log(f'{name} timed out')
        return False

    if not (yield from run('open', lambda: motion.gripper(False), 10)):
        finish('open_failed')

    def pad_geometry(side):
        """패드 충돌 박스 → (pad prim 로컬 중심, 로컬 축 u_in/u_tip/u_w, 치수 L[in,tip,w]). 장면 초기 자세 기준."""
        pad = stage.GetPrimAtPath(f'{RP}/gripper_{side}_inner_finger_pad')
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        box = next(p for p in Usd.PrimRange(pad, Usd.TraverseInstanceProxies())
                   if '/collisions/' in str(p.GetPath()) and p.IsA(UsdGeom.Cube) and 'rubber_cap' not in str(p.GetPath())
                   and 'handle_pad' not in str(p.GetPath()))
        h = float(UsdGeom.Cube(box).GetSizeAttr().Get()) / 2.0
        M = cache.GetLocalToWorldTransform(box)
        C = np.array([list(M.Transform(Gf.Vec3d(sx * h, sy * h, sz * h))) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        other_side = 'right' if side == 'left' else 'left'
        pad_o = stage.GetPrimAtPath(f'{RP}/gripper_{other_side}_inner_finger_pad')
        c_o = np.array(world_pose(str(pad_o.GetPath()))[0])
        c = C.mean(0)
        e = [C[1] - C[0], C[2] - C[0], C[4] - C[0]]
        L = [float(np.linalg.norm(v)) for v in e]
        U = [v / n for v, n in zip(e, L)]
        inward = c_o - c
        i_in = int(np.argmax([abs(float(np.dot(u, inward))) for u in U]))
        rest = [i for i in range(3) if i != i_in]
        gb = np.array(world_pose(f'{RP}/gripper_robotiq_base_link')[0])
        i_tip = max(rest, key=lambda i: L[i])
        i_w = [i for i in rest if i != i_tip][0]
        u_in = U[i_in] * np.sign(float(np.dot(U[i_in], inward)))
        u_tip = U[i_tip] * (1.0 if float(np.dot(U[i_tip], c - gb)) > 0 else -1.0)
        u_w = np.cross(u_in, u_tip)
        pp, pq = world_pose(str(pad.GetPath()))
        Rp = _quat_to_rotm(pq)
        loc = lambda v: Rp.T @ v                                  # noqa: E731
        return {'pad': pad, 'c_loc': loc(c - np.array(pp)), 'u_in': loc(u_in), 'u_tip': loc(u_tip), 'u_w': loc(u_w),
                'L_in': L[i_in], 'L_tip': L[i_tip], 'L_w': L[i_w]}


    def pad_world(g):
        pp, pq = world_pose(str(g['pad'].GetPath()))
        R = _quat_to_rotm(pq)
        return (np.array(pp) + R @ g['c_loc'], R @ g['u_in'], R @ g['u_tip'], R @ g['u_w'])


    def item_state():
        p, q = world_pose(rb_item)
        R = _quat_to_rotm(q)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
        return np.array(p, float), np.array(q, float), tilt

    def tcp_frame_vectors():
        """TCP 프레임 안에서 접근축 · 닫힘축(왼→오른 패드) · 패드 위치."""
        p_tcp, q_tcp = world_pose(rcfg['tcp_prim'])
        R = _quat_to_rotm(q_tcp)
        pl = np.array(world_pose(f'{rprim}/gripper_left_inner_finger_pad')[0])
        pr = np.array(world_pose(f'{rprim}/gripper_right_inner_finger_pad')[0])
        base = world_pose(f'{rprim}/gripper_robotiq_140_base_link')
        if base is None:
            base = world_pose(f'{rprim}/gripper_robotiq_base_link')
        pg = np.array(base[0])
        close = R.T @ (pr - pl)
        close /= np.linalg.norm(close)
        app_ = R.T @ (np.array(p_tcp) - pg)
        app_ -= np.dot(app_, close) * close
        app_ /= np.linalg.norm(app_)
        return app_, close, R.T @ (pl - np.array(p_tcp)), R.T @ (pr - np.array(p_tcp))

    if not (yield from run('table_clear', lambda: motion.goto_joints(_TABLE_CLEAR_Q), 20)):
        finish('table_clear_failed')
    obs_pos = np.array([store_xy[0], store_xy[1], table_z_guess + 0.55]) - np.append(fwd * 0.12, 0)
    p_tc, q_tc = world_pose(rcfg['tcp_prim'])
    log(f'table_clear TCP={np.round(p_tc, 3).tolist()} q={np.round(q_tc, 3).tolist()} · down_q={np.round(down_q, 3).tolist()} '
        f'reach(down_q)={motion.can_reach(obs_pos, down_q)} reach(q_tc)={motion.can_reach(obs_pos, np.array(q_tc))}')
    if not motion.can_reach(obs_pos, down_q) and motion.can_reach(obs_pos, np.array(q_tc)):
        down_q = np.array(q_tc, float)
    if not (yield from run('observe', lambda: motion.goto(obs_pos, down_q), 20)):
        finish('observe_unreachable')
    yield from frames(30)

    depth = yield from task.depth()
    H, W = depth.shape
    cam_prim = stage.GetPrimAtPath(task.camera.cam_prim)
    cam = UsdGeom.Camera(cam_prim)
    fl = cam.GetFocalLengthAttr().Get()
    hap = cam.GetHorizontalApertureAttr().Get()
    fx = W * fl / hap
    fy_ = fx
    cxp, cyp = W / 2.0, H / 2.0
    M = UsdGeom.Xformable(cam_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    Rc = np.array([[M[i][j] for j in range(3)] for i in range(3)]).T   # 열 = 카메라 축 (USD 행벡터 규약)
    tc = np.array(M.ExtractTranslation(), float)
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    ok = np.isfinite(depth) & (depth > 0.30) & (depth < 3.0)          # 0.30 m 이내 = 자기 손가락
    zc = depth[ok]
    xc = (uu[ok] - cxp) / fx * zc
    yc = (vv[ok] - cyp) / fy_ * zc
    pc_cam = np.stack([xc, -yc, -zc], 1)                     # USD 카메라: -Z 시선 · +Y 위
    Rn = Rc / np.linalg.norm(Rc, axis=0)
    pts = pc_cam @ Rn.T + tc

    # ── 2) CV: 테이블 평면 · 높이층 · 손잡이 바 ────────────────────────────
    near = np.linalg.norm(pts[:, :2] - store_xy, axis=1) < 0.40
    P = pts[near]
    hz, edges = np.histogram(P[:, 2], bins=np.arange(0.3, 1.6, 0.005))
    z_table = float(edges[np.argmax(hz)] + 0.0025)            # 가장 많은 층 = 테이블 상판
    obj = P[(P[:, 2] > z_table + 0.02) & (P[:, 2] < z_table + 0.45)]   # 공구상자 높이 범위
    if len(obj) < 200:
        finish(f'cv_no_object (n={len(obj)})')
    # 연결: 보관 위치에 가장 가까운 덩어리 (xy 격자 연결 성분)
    g = 0.01
    ij = np.floor(obj[:, :2] / g).astype(int)
    cells = {}
    for k, c in enumerate(map(tuple, ij)):
        cells.setdefault(c, []).append(k)
    seed = min(cells, key=lambda c: np.linalg.norm((np.array(c) + 0.5) * g - store_xy))
    comp, stack = {seed}, [seed]
    while stack:
        c = stack.pop()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (c[0] + dx, c[1] + dy)
                if n in cells and n not in comp:
                    comp.add(n)
                    stack.append(n)
    obj = obj[[k for c in comp for k in cells[c]]]
    z_top = float(np.percentile(obj[:, 2], 99.5))
    # 상자 윗면(최상단 6 mm 층)의 양 끝 중점 → 몸통 중심·긴 축 (손잡이 없음)
    bar = obj[obj[:, 2] > z_top - 0.006]
    if len(bar) < 30:
        finish(f'cv_no_body_top (n={len(bar)})')
    c0_ = bar[:, :2].mean(0)
    evals, evecs = np.linalg.eigh(np.cov((bar[:, :2] - c0_).T))
    u_bar = evecs[:, 1]
    pa_ = (bar[:, :2] - c0_) @ u_bar
    pp_ = (bar[:, :2] - c0_) @ evecs[:, 0]
    bar_len = float(np.percentile(pa_, 99) - np.percentile(pa_, 1))
    bar_wid = float(np.percentile(pp_, 99) - np.percentile(pp_, 1))
    cv_center_raw = c0_.copy()
    c_bar = c0_ + u_bar * float(np.percentile(pa_, 99) + np.percentile(pa_, 1)) / 2 + evecs[:, 0] * float(np.percentile(pp_, 99) + np.percentile(pp_, 1)) / 2
    top_band = bar
    bar_wid_top = bar_wid
    z_shell = z_top
    body = obj[obj[:, 2] < z_shell + 0.01]
    body_c = body[:, :2].mean(0) if len(body) else c_bar
    z_hook = z_shell + args.hook_frac * (z_top - z_shell)
    cv = {'z_table': z_table, 'z_shell_top': z_shell, 'z_bar_top': z_top, 'bar_center_xy': c_bar.tolist(),
          'bar_axis_xy': u_bar.tolist(), 'bar_len': bar_len, 'bar_width': bar_wid, 'z_hook': z_hook,
          'window_h_est': z_top - z_shell - bar_wid, 'n_obj': int(len(obj)), 'n_bar': int(len(bar)),
          'body_center_xy': body_c.tolist(), 'bar_center_raw_xy': cv_center_raw.tolist(), 'bar_width_top': bar_wid_top, 'n_top': int(len(top_band))}
    result['cv'] = cv
    z_top_cv = result['cv']['z_bar_top']
    bar_ctr = np.array([c_bar[0], c_bar[1], z_top_cv - args.body_grip_depth])
    if args.body_grasp:
        log(f'몸통 잡기: 윗면 z {z_top_cv:.3f} · 닫힌 패드 중심 목표 z {bar_ctr[2] + args.td_up:.3f} (윗면 -{args.body_grip_depth * 1000:.0f} mm) · CV 폭 {result["cv"]["bar_width"] * 1000:.0f} mm 길이 {result["cv"]["bar_len"] * 1000:.0f} mm')
    n_b = np.array([-u_bar[1], u_bar[0]])                                  # 바에 수직 (수평) = 닫힘축 후보
    app_l, close_l, _o_l, _o_r = tcp_frame_vectors()                         # (패드 프림 원점은 패드 상자 중심이 아님 → 아래에서 상자 중심 사용)
    B_t = np.column_stack([app_l, close_l, np.cross(app_l, close_l)])
    _g_l, _g_r = pad_geometry('left'), pad_geometry('right')

    def pad_centers_tcp():
        p_t_, q_t_ = world_pose(rcfg['tcp_prim'])
        R_t_ = _quat_to_rotm(q_t_)
        return [R_t_.T @ (pad_world(g_)[0] - np.array(p_t_)) for g_ in (_g_l, _g_r)]

    pad_l, pad_r = pad_centers_tcp()
    mid_open = 0.5 * (pad_l + pad_r)
    log(f'  패드 상자 크기 {[round(_g_l[k], 3) for k in ("L_in", "L_tip", "L_w")]} · 원점→상자 중심 TCP 프레임 차이 '
        f'{np.round(mid_open - 0.5 * (_o_l + _o_r), 3).tolist()} (접근축 {float(np.dot(mid_open - 0.5 * (_o_l + _o_r), app_l)):+.3f})')

    def td_quat(psi):
        aw = np.array([0.0, 0.0, -1.0])
        c_w = np.array([math.cos(psi), math.sin(psi), 0.0])
        return _rotm_to_quat(np.column_stack([aw, c_w, np.cross(aw, c_w)]) @ B_t.T)

    def td_tcp(Pmid, psi, mid_l):
        q = td_quat(psi)
        return np.asarray(Pmid, float) - _quat_to_rotm(q) @ mid_l, q

    psi0 = None
    for cand in (math.atan2(n_b[1], n_b[0]), math.atan2(-n_b[1], -n_b[0])):
        pts = [bar_ctr + np.array([0, 0, 0.22]), bar_ctr + np.array([0, 0, args.td_up + args.td_dz + 0.0]),
               bar_ctr + np.array([0, 0, args.td_up + args.lift])]
        if all(motion.can_reach(*td_tcp(P, cand, mid_open)) for P in pts):
            psi0 = cand
            break
    if psi0 is None:
        psi0 = math.atan2(n_b[1], n_b[0])
        log('WARN 위에서 집기 IK 사전확인 실패 · 그대로 시도')
    def td_ik_elbow_up(pos, quat):
        """팔꿈치가 위·로봇 쪽으로 가는 해(관절3 > 0, 관절5 > 0)를 로컬 풀이기로 직접 푼다 (TCP 자세 기준)."""
        quat = np.asarray(quat, float) / np.linalg.norm(quat)
        base = world_pose(motion.base)
        motion.ik.set_robot_base_pose(*base)
        q_now = np.array(motion._positions(motion.arm), float)
        sols = []
        for q2 in (-100, -82, -65):
            for q3 in (30, 44, 60):
                for q6d in (np.rad2deg(q_now[5]), 0.0, 90.0, -90.0, 180.0):
                    sd = np.deg2rad([np.rad2deg(q_now[0]), q2, q3, 90 - q2 - q3, 90.0, q6d])
                    sol, res = motion._solve_local(sd, np.asarray(pos, float), quat, iters=150)
                    if res[0] < 0.002 and res[1] < 0.02 and motion._within_limits(motion.arm, sol) and sol[2] > 0.1 and sol[4] > 0.5:
                        sols.append((np.asarray(sol, float), res))
        log(f'  위쪽 해 후보 {len(sols)}개')
        if not sols:
            return None
        return min(sols, key=lambda t: float(np.max(np.abs(t[0] - q_now))))[0]
    P_open = bar_ctr + np.array([0, 0, args.td_up + args.td_dz])           # 열린 패드 중심 (닫히며 td_dz 만큼 내려감)
    for name, P, to in (('td_pre_high', bar_ctr + np.array([0, 0, 0.24]), 25), ('td_pre', P_open + np.array([0, 0, 0.10]), 15),
                        ('td_down', P_open, 15)):
        pos, q = td_tcp(P, psi0, mid_open)
        if name == 'td_pre_high' and args.elbow_up:
            sol_up = td_ik_elbow_up(pos, q)
            log(f'  팔꿈치 위쪽 해: {None if sol_up is None else np.round(np.rad2deg(sol_up), 0).tolist()}')
            if sol_up is not None:
                (yield from run('td_pre_high_joint', lambda sol_up=sol_up: motion.goto_joints(sol_up), 30))
        if not (yield from run(name, lambda pos=pos, q=q: motion.goto(pos, q), to)):
            finish(f'{name}_failed')
    yield from frames(60)
    _both = [0]

    def clamp_fn():
        if args.current_scene:
            left_force = sum(v for k, v in CF['f'].items() if k.startswith('Lpad:'))
            right_force = sum(v for k, v in CF['f'].items() if k.startswith('Rpad:'))
            _both[0] = _both[0] + 1 if left_force > 5.0 and right_force > 5.0 else 0
            if _both[0] >= 2:
                current = motion._positions(motion.finger).astype(float).copy()
                motion._finger_direct(current)
                motion.grip_hold = float(current[0])
                motion._gripping = True
                log(f'양쪽 패드 접촉에서 닫힘 정지: 각도 {math.degrees(current[0]):.2f}° · 접촉력 {left_force:.1f}/{right_force:.1f} N')
                return 'done'
        r_ = motion.gripper(True)
        if args.current_scene and r_ == 'done':
            log('양쪽 접촉 확인 없이 그리퍼 닫힘 완료 → 파지 실패')
            return 'fail'
        return r_

    if not (yield from run('td_clamp', clamp_fn, 10)):
        finish('clamp_failed')
    yield from frames(60)
    if args.td_squeeze > 0:
        _tgt = np.array(motion.closed, float).copy()
        _cap = float(min(float(motion.close_threshold), 0.643))
        _ratio = (_cap + math.radians(args.td_squeeze) - float(motion.opened[0])) / max(1e-6, float(motion.closed[0] - motion.opened[0]))
        _cmd = np.array(motion.opened, float) + _ratio * (np.array(motion.closed, float) - np.array(motion.opened, float))
        motion.grip_hold = float(_cap + math.radians(args.td_squeeze))
        motion._finger_direct(_cmd)
        log(f'  조임 보강: 손가락 목표 {np.rad2deg(motion.grip_hold):.1f}° (상한 {np.rad2deg(_cap):.1f}° + {args.td_squeeze:.0f}°) · closed={np.round(np.rad2deg(np.array(motion.closed, float)), 1).tolist()}')
        yield from frames(60)
    pl2, pr2 = pad_centers_tcp()
    mid_closed = 0.5 * (pl2 + pr2)
    motion._gripping = True
    pos, q = td_tcp(bar_ctr + np.array([0, 0, args.td_up + args.lift]), psi0, mid_closed)
    if not (yield from run('td_lift', lambda: motion.goto(pos, q), 20)):
        finish('lift_failed')
    yield from frames(120)
    p_l, _, tilt_l = item_state()
    rise = float(p_l[2] - p0_item[2])
    result['stages']['lift'] = {'rise_m': rise, 'tilt_deg': tilt_l}
    log(f'lift: 상승 {rise:.3f} m · 기울기 {tilt_l:.1f}°')
    if rise < 0.05:
        finish('hook_lift_failed')

    # 홈 · 운반 경로 (UR 베이스 둘레로 공전하며 손목도 같이 회전)
    sp, sq = world_pose(slots[slot_name])
    sp = np.array(sp, float)
    Rs = _quat_to_rotm(sq)
    slot_x, slot_y = Rs[:, 0], Rs[:, 1]
    z_slot = float(sp[2])
    z_bar_above_bottom = float(bar_ctr[2] - result['cv']['z_table'])
    P_slot = np.array([sp[0], sp[1], z_slot + z_bar_above_bottom + args.td_up])        # 닫힌 패드 중심 (상자 바닥 = 홈 바닥)
    if args.occupied and args.occupied != slot_name:
        away = sp[:2] - np.array(world_pose(slots[args.occupied])[0][:2])
        away /= np.linalg.norm(away)
        P_slot[:2] += away * args.occ_bias
        log(f'이웃 {args.occupied} 반대쪽으로 놓기 목표 {args.occ_bias * 1000:.0f} mm 치우침')
    P_lift = bar_ctr + np.array([0, 0, args.td_up + args.lift])
    z_carry = max(P_lift[2] + 0.03, P_slot[2] + args.carry_z)
    ur = np.array(world_pose(f'{rprim}/ur_base_link')[0])
    v0, v1 = P_lift[:2] - ur[:2], P_slot[:2] - ur[:2]
    phi0, phi1 = math.atan2(v0[1], v0[0]), math.atan2(v1[1], v1[0])
    dphi = (phi1 - phi0 + math.pi) % (2 * math.pi) - math.pi
    r0, r1 = np.linalg.norm(v0), np.linalg.norm(v1)
    psi1 = math.atan2(slot_y[1], slot_y[0])                               # 닫힘축 = 홈 짧은 변 → 바 = 홈 긴 변
    need = psi1 - psi0 - dphi
    dyaw = (need + math.pi / 2) % math.pi - math.pi / 2                   # 패드는 좌우 대칭 → 180° 주기
    n = max(1, int(max(abs(math.degrees(dphi)), abs(math.degrees(dphi + dyaw))) // 6))
    wps = [('td_carry_up', np.array([P_lift[0], P_lift[1], z_carry]), psi0)]
    for k in range(1, n + 1):
        f = k / n
        ang = phi0 + dphi * f
        rr = r0 + (r1 - r0) * f
        wps.append((f'td_orbit{k}', np.array([ur[0] + rr * math.cos(ang), ur[1] + rr * math.sin(ang), z_carry]), psi0 + (dphi + dyaw) * f))
    from coop import robot_hardware as _rh
    slot_depth = float(_rh.TRAY_LAYOUTS['gripper'][slot_name][4])
    above_dz = slot_depth + 0.05
    wps += [('slot_above', P_slot + np.array([0, 0, above_dz]), psi0 + dphi + dyaw),
            ('slot_down', P_slot + np.array([0, 0, 0.005]), psi0 + dphi + dyaw)]
    result['place_plan'] = {'dphi_deg': math.degrees(dphi), 'dyaw_deg': math.degrees(dyaw), 'z_carry': float(z_carry)}
    log(f'운반 경유점 {len(wps)}개 · 공전 {math.degrees(dphi):.0f}° · 손목 {math.degrees(dyaw):.0f}° · 운반고 {z_carry:.3f} · 홈 깊이 {slot_depth:.3f}')
    def _ik_chain(poses):
        """경유점 자세들을 앞 해를 시드로 이어서 풀어 연속적인 관절 경로를 만든다 (분기 점프 없음)."""
        base_ = world_pose(motion.base)
        motion.ik.set_robot_base_pose(*base_)
        qp = np.array(motion._positions(motion.arm), float)
        out = [qp.copy()]
        for pos_, quat_ in poses:
            quat_ = np.asarray(quat_, float) / np.linalg.norm(quat_)
            tq = q_mul(quat_, q_inv(motion.tcp_rotation))
            tp = np.asarray(pos_, float) - q_rot(tq, motion.tcp_offset)
            sol, ok = motion.ik.compute_inverse_kinematics('tool0', tp, tq, warm_start=qp,
                                                           position_tolerance=0.003, orientation_tolerance=0.03)
            if not ok or not motion._within_limits(motion.arm, sol):
                return None
            qp = np.asarray(sol, float)
            out.append(qp.copy())
        return out

    def _play_path(qs, vmax=None):
        """관절 경로를 min-jerk 시간배분으로 멈춤 없이 한 번에 재생."""
        vmax = float(args.carry_speed if vmax is None else vmax)
        qs = [np.asarray(q_, float) for q_ in qs]
        seg = [float(np.max(np.abs(qs[i + 1] - qs[i]))) for i in range(len(qs) - 1)]
        L = sum(seg)
        T = max(0.8, 1.875 * L / vmax)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        log(f'  관절 연속 회전: 경로 {len(qs)}점 · J1 {math.degrees(qs[-1][0] - qs[0][0]):+.0f}° · {T:.1f}s')
        t0 = sim_t[0]
        while sim_t[0] - t0 < T:
            u = (sim_t[0] - t0) / T
            d = L * (u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
            i = min(max(int(np.searchsorted(cum, d, side='right')) - 1, 0), len(seg) - 1)
            f = 0.0 if seg[i] <= 1e-9 else (d - cum[i]) / seg[i]
            _qc = qs[i] + (qs[i + 1] - qs[i]) * min(max(f, 0.0), 1.0)
            motion._plan_to(_qc)
            yield from frames()
        t1 = sim_t[0]
        while sim_t[0] - t1 < 2.0 and float(np.max(np.abs(np.array(motion._positions(motion.arm)) - qs[-1]))) > math.radians(1.5):
            motion._plan_to(qs[-1])
            yield from frames()

    def _goto2(pos_, quat_):
        """motion.goto 가 IK 분기 때문에 실패하면, 현재 관절을 시드로 직접 풀어(연속 해) 같은 방식으로 명령한다."""
        r_ = motion.goto(pos_, quat_)
        if r_ != 'fail':
            return r_
        quat_ = np.asarray(quat_, float) / np.linalg.norm(quat_)
        tq = q_mul(quat_, q_inv(motion.tcp_rotation))
        tp = np.asarray(pos_, float) - q_rot(tq, motion.tcp_offset)
        motion.ik.set_robot_base_pose(*world_pose(motion.base))
        qn = np.array(motion._positions(motion.arm), float)
        sol, ok = motion.ik.compute_inverse_kinematics('tool0', tp, tq, warm_start=qn,
                                                       position_tolerance=0.003, orientation_tolerance=0.03)
        if not ok or not motion._within_limits(motion.arm, sol):
            return 'fail'
        motion._plan_to(np.asarray(sol, float))
        return 'running'

    _orb = [w[0] for w in wps if w[0].startswith('td_orbit')]
    _orb_done = [False]
    _orb_ok = [False]
    for name, P, psi in wps:
        pos, q = td_tcp(P, psi, mid_closed)
        if _orb and name.startswith('td_orbit'):          # 공전 구간은 관절 경로를 한 번에 재생
            if not _orb_done[0]:
                _orb_done[0] = True
                _poses = [td_tcp(P_, psi_, mid_closed) for n_, P_, psi_ in wps if n_.startswith('td_orbit')]
                _chain = _ik_chain(_poses)
                if _chain is not None:
                    yield from _play_path(_chain)
                    p_c, _, t_c = item_state()
                    result['stages']['td_orbit'] = {'item': p_c.tolist(), 'tilt_deg': t_c}
                    if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
                        finish('dropped_during_td_orbit')
                    _orb_ok[0] = True
                else:
                    log('  관절 경로 IK 실패 → 경유점 방식으로 대체')
            if _orb_ok[0]:
                continue
        _wc = [0]
        _offc = [np.zeros(3)]

        def wp_fn(pos=pos, q=q, name=name):
            if name in ('slot_above', 'slot_down') and not args.no_slot_track:
                # 계획 때 잡은 홈 위치(sp) 이후 로봇 본체가 밀려 움직일 수 있음 (실측 A: 약 8 mm) → 홈 실시간 위치로 xy 보정
                if _wc[0] == 0:                                   # 단계 시작 때 한 번만 계산해 고정 (매 스텝 바꾸면 궤적이 계속 재계획돼 수렴 못 함)
                    _offc[0] = np.array(world_pose(slots[slot_name])[0], float) - sp
                    _offc[0][2] = 0.0
                    log(f'  {name}: 홈 실시간-계획 오프셋 {np.round(_offc[0][:2] * 1000, 1).tolist()} mm 보정')
                r_ = _goto2(pos + _offc[0], q)
            else:
                r_ = _goto2(pos, q)
            _wc[0] += 1
            return r_

        if name == 'td_carry_up' or name.startswith('td_orbit'):      # 연속 운반: 경유점 근처면 서지 않고 다음 점으로
            _t0 = sim_t[0]
            ok_ = False
            while sim_t[0] - _t0 < 20 and sim_t[0] < args.timeout:
                _pt, _qt = world_pose(rcfg['tcp_prim'])
                _ang = 2 * math.acos(min(1.0, abs(float(np.dot(_qt, q / np.linalg.norm(q))))))
                if np.linalg.norm(np.array(_pt) - pos) < args.carry_blend_m and _ang < math.radians(8):
                    ok_ = True
                    break
                if wp_fn() == 'fail':
                    break
                yield from frames()
            if ok_:
                p_c, _, t_c = item_state()
                if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
                    finish(f'dropped_during_{name}')
                continue
        ok_ = (yield from run(name, wp_fn, 20 if name != 'slot_down' else 5))
        if not ok_ and name == 'slot_down' and args.search_mm > 0:
            d = args.search_mm / 1000.0
            tries = [(+d, 0), (-d, 0), (0, +d), (0, -d), (+2 * d, 0), (-2 * d, 0), (0, +2 * d), (0, -2 * d)]
            for kk, (da, db) in enumerate(tries, 1):
                off = np.append(slot_y[:2] * da + slot_x[:2] * db, 0.0)
                _lo = np.array(world_pose(slots[slot_name])[0], float) - sp
                _lo[2] = 0.0
                if args.no_slot_track:
                    _lo[:] = 0.0
                (yield from run(f'search{kk}_up', lambda pos=pos, q=q, off=off, _lo=_lo: motion.goto(pos + _lo + off + np.array([0, 0, 0.03]), q), 5))
                ok_ = (yield from run(f'search{kk}_down', lambda pos=pos, q=q, off=off, _lo=_lo: motion.goto(pos + _lo + off, q), 5))
                if ok_:
                    log(f'  넣기 탐색 {kk}회째 성공 (홈 짧은변 {da * 1000:+.0f} mm · 긴변 {db * 1000:+.0f} mm)')
                    result['insert_search'] = {'tries': kk, 'a_mm': da * 1000, 'b_mm': db * 1000}
                    break
            else:
                result['insert_search'] = {'tries': len(tries), 'ok': False}
        if not ok_ and name == 'slot_down':
            p_f, q_f, t_f = item_state()
            d = p_f - sp
            log(f'  slot_down 막힘: 상자-홈 차이 긴변 {np.dot(d, slot_x):+.3f} 짧은변 {np.dot(d, slot_y):+.3f} 높이 {d[2]:+.3f} 기울기 {t_f:.1f}°')
            result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f, 'blocked': True}
            finish('slot_down_blocked')
        if not ok_:
            p_f, _, t_f = item_state()
            result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f}
            finish(f'{name}_failed')
        yield from frames(24 if name != 'slot_above' else 60)
        p_c, q_c, t_c = item_state()
        xb = _quat_to_rotm(q_c)[:2, 0]
        yaw_s = (math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2])))) + 90) % 180 - 90
        result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c, 'yaw_vs_slot_deg': yaw_s}
        log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}° · 홈 대비 yaw {yaw_s:+.1f}°')
        if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
            finish(f'dropped_during_{name}')
    yield from frames(120)
    if not (yield from run('td_release', lambda: motion.gripper(False), 10)):
        finish('release_failed')
    yield from frames(60)
    motion._gripping = False
    p_rel, q_rel = world_pose(rcfg['tcp_prim'])
    p_rel = np.array(p_rel, float)
    q_rel = np.array(q_rel, float)
    released_ok = (yield from run('td_retreat_up', lambda: motion.goto(p_rel + np.array([0, 0, 0.25]), q_rel), 15))
    p_c, _, t_c = item_state()
    result['stages']['td_retreat_up'] = {'item': p_c.tolist(), 'tilt_deg': t_c}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}°')
    yield from frames(240)
    if not released_ok:
        finish('retreat_failed')
    pf, _, tilt = item_state()
    live_slot = np.array(world_pose(slots[slot_name])[0])
    if np.linalg.norm(pf[:2] - live_slot[:2]) > 0.03 or tilt > 5.0 or abs(pf[2] - live_slot[2]) > 0.015:
        finish('not_seated')
    mc = _mesh_center_and_z_bounds_world(item_prim)
    if mc is None:
        finish('settled_mesh_missing')
    base_p, base_q = world_pose(robot_base_path(rcfg))
    base_inv = q_inv(yaw_quat(base_q))
    # Reuse the verified closed-pad geometry for the existing workbench regrasp.
    grip_depth = float(bar_ctr[2] + args.td_up - z_table)
    pick_pos, pick_q = td_tcp(np.array([pf[0], pf[1], pf[2] + grip_depth]),
                              psi0 + dphi + dyaw, mid_closed)
    task.held.update(item=item_prim, item_rb=rb_item, item_id=slot_name,
                     in_base_tray=True, approach='top',
                     toolbox_tcp_above_base=float(pick_pos[2] - pf[2]),
                     toolbox_tray_pose=(q_rot(base_inv, pick_pos - base_p), q_mul(base_inv, pick_q)),
                     toolbox_settled_center=q_rot(base_inv, mc[0] - base_p))


class ToolboxPick(ArmTask):
    """One arm command, driven by RobotArm after each existing physics step."""

    def _plan(self):
        return []

    def __init__(self, *args, world, camera, **kwargs):
        super().__init__(*args, **kwargs)
        self.world, self.camera = world, camera
        self.stage = _stage()
        self.sim_t = [world.current_time]
        self.deadline = time.monotonic() + 240.0
        self.contacts = {'f': {}}
        self._subscription = None
        self._sequence = self._execute()

    def _execute(self):
        item = self.cfg['items'].get(self.arg)
        if (not item or item.get('blocked_reason') or self.held.get('item')
                or self.attach or item.get('teleport') or not self.pick_to_base_tray):
            finish('physical_pick_unavailable')
        self.item_path = ((item.get('prim_by_robot') or {}).get(self.rcfg['name'])
                          or item['prim'])
        detected = self._cv_pose_world()
        if detected is None or not self.stage.GetPrimAtPath(self.item_path).IsValid():
            finish('item_or_cv_missing')
        self.cv_world = detected[0]
        self._subscribe_contacts()
        yield from sequence(self, self.cv_world[:2])

    def _subscribe_contacts(self):
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools, PhysxSchema

        root = self.rcfg['prim']
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            bodies = [self.stage.GetPrimAtPath(resolve_rigid_body_path(self.item_path))]
            bodies.extend(p for p in Usd.PrimRange(self.stage.GetPrimAtPath(root))
                          if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().startswith('gripper_'))
            for body in bodies:
                PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr().Set(0.0)

        def on_contact(headers, data):
            for header in headers:
                paths = [str(PhysicsSchemaTools.intToSdfPath(c))
                         for c in (header.collider0, header.collider1)]
                for item, other in (paths, paths[::-1]):
                    if not (item == self.item_path or item.startswith(self.item_path + '/')):
                        continue
                    if not other.startswith(root + '/gripper_') or 'finger_pad' not in other:
                        continue
                    side = 'Lpad:' if 'left' in other else 'Rpad:'
                    contacts = data[header.contact_data_offset:
                                    header.contact_data_offset + header.num_contact_data]
                    force = sum(math.sqrt(sum(float(v) ** 2 for v in c.impulse))
                                for c in contacts) / self.world.get_physics_dt()
                    self.contacts['f'][side] = self.contacts['f'].get(side, 0.) + force

        self._subscription = get_physx_simulation_interface().subscribe_contact_report_events(on_contact)

    def depth(self):
        if self.camera is None or not self.camera._ensure_replicator():
            finish('wrist_camera_missing')
        for _ in range(6):
            yield
        depth = np.array(self.camera._ann_depth.get_data(), dtype=np.float32, copy=True)
        if depth.ndim != 2 or not depth.size:
            finish('no_depth')
        return depth

    def close(self):
        self._sequence.close()
        self._subscription = None

    def step(self, sim_now):
        self.sim_t[0] = sim_now
        try:
            if time.monotonic() >= self.deadline:
                finish('command_deadline')
            next(self._sequence)
        except StopIteration:
            self.done = self.ok = True
        except Exception as exc:
            log(f'{self.arg}: {type(exc).__name__}: {exc}')
            self.done = True
            self.reason = 'toolbox_pick_unverifiable'
        finally:
            self.contacts['f'].clear()
        if self.done:
            self.close()
