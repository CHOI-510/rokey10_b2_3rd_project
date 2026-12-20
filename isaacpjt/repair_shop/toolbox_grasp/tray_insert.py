"""Pocket transfer, insertion, and physical seating verification from #109."""

import math

import numpy as np

from arm_link import (_mesh_center_and_z_bounds_world, _quat_to_rotm, q_inv, q_mul, q_rot,
                      resolve_rigid_body_path, world_pose)
from shop_config import load_motion
from .errors import finish, log


def insert(task, args, bar_ctr, mid_closed, psi0, td_tcp, item_state, frames, run, result, z_table):
    motion, rcfg, sim_t = task.m, task.rcfg, task.sim_t
    rprim, item_prim, slot_name = rcfg['prim'], task.item_path, task.arg
    slots = rcfg['base_tray_slots']
    rb_item = resolve_rigid_body_path(item_prim)
    grip_hold = motion.grip_hold                      # finger angle of the force-verified clamp, lost on release
    pocket_cfg = load_motion()['toolbox_pocket']
    goto2_pos_tol = float(pocket_cfg['tray_insert_goto2_pos_tol_m'])
    goto2_ang_tol = math.radians(float(pocket_cfg['tray_insert_goto2_ang_tol_deg']))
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
    slot_depth = task.rcfg['base_tray_slot_sizes'][slot_name][2]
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
        tcp = world_pose(rcfg['tcp_prim'])
        if tcp is not None:
            pos_err = float(np.linalg.norm(np.array(tcp[0], float) - np.asarray(pos_, float)))
            ang_err = 2.0 * math.acos(min(1.0, abs(float(np.dot(tcp[1], quat_)))))
            if pos_err < goto2_pos_tol and ang_err < goto2_ang_tol:
                return 'done'
        return 'running'

    _orb = [w[0] for w in wps if w[0].startswith('td_orbit')]
    _orb_done = [False]
    _orb_ok = [False]
    for name, P, psi in wps:
        pos, q = td_tcp(P, psi, mid_closed)
        if name in ('slot_above', 'slot_down'):
            # The box can settle between the pads during lift and carry.
            # Keep the actual box-to-TCP transform when targeting the slot.
            box_pos, box_q, _ = item_state()
            tcp_pos, tcp_q = world_pose(rcfg['tcp_prim'])
            box_inv = q_inv(box_q)
            slot_q = sq
            if np.dot(_quat_to_rotm(box_q)[:, 0], slot_x) < 0:
                slot_q = q_mul(sq, (0., 0., 0., 1.))
            box_target = np.array([P[0], P[1], z_slot + (P[2] - P_slot[2])])
            pos = box_target + q_rot(slot_q, q_rot(box_inv, tcp_pos - box_pos))
            q = q_mul(slot_q, q_mul(box_inv, tcp_q))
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
    pf, object_q, tilt = item_state()
    seated_slot = world_pose(slots[slot_name])
    if seated_slot is None:
        finish('dedicated_slot_missing')
    live_slot, slot_q = seated_slot
    slot_inv = q_inv(slot_q)
    if np.linalg.norm(pf[:2] - live_slot[:2]) > 0.03 or tilt > 5.0 or abs(pf[2] - live_slot[2]) > 0.015:
        finish('not_seated')
    mc = _mesh_center_and_z_bounds_world(item_prim)
    if mc is None:
        finish('settled_mesh_missing')
    # Reuse the verified closed-pad geometry for the existing workbench regrasp.
    grip_depth = float(bar_ctr[2] + args.td_up - z_table)
    pick_pos, pick_q = td_tcp(np.array([pf[0], pf[1], pf[2] + grip_depth]),
                              psi0 + dphi + dyaw, mid_closed)
    task.held.update(item=item_prim, item_rb=rb_item, item_id=slot_name,
                     in_base_tray=True, approach='top',
                     toolbox_tcp_above_base=float(pick_pos[2] - pf[2]),
                     toolbox_slot_pose=(q_rot(slot_inv, pick_pos - live_slot), q_mul(slot_inv, pick_q)),
                     toolbox_slot_body_offset=q_rot(slot_inv, pf - live_slot),
                     toolbox_slot_orientation=q_mul(slot_inv, object_q),
                     toolbox_grip_hold=None if grip_hold is None else float(grip_hold))
