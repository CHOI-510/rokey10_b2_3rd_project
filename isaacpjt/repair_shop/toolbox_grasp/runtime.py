"""Frame-driven extraction of PR #106's top-down body grasp and tray insertion."""

from contextlib import nullcontext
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


from .errors import GraspFailed, finish, log
from .precision import depth_points_world, refine_body
from .tray_insert import insert


def observe_top(motion, rcfg, store_xy, table_z_guess, fwd, down_q, run, frames):
    """Move and settle at the original overhead observation pose."""
    if not (yield from run('table_clear', lambda: motion.goto_joints(_TABLE_CLEAR_Q), 20)):
        finish('table_clear_failed')
    from shop_config import load_common

    profile = load_common('manipulation/observation_profiles.yaml')['profiles']['toolbox_top']
    obs_pos = np.array([*store_xy, table_z_guess + profile['height_above_table_m']])
    obs_pos -= np.append(fwd * profile['rearward_offset_m'], 0)
    p_tc, q_tc = world_pose(rcfg['tcp_prim'])
    log(f'table_clear TCP={np.round(p_tc, 3).tolist()} q={np.round(q_tc, 3).tolist()} · down_q={np.round(down_q, 3).tolist()} '
        f'reach(down_q)={motion.can_reach(obs_pos, down_q)} reach(q_tc)={motion.can_reach(obs_pos, np.array(q_tc))}')
    if not motion.can_reach(obs_pos, down_q) and motion.can_reach(obs_pos, np.array(q_tc)):
        down_q = np.array(q_tc, float)
    if not (yield from run('observe', lambda: motion.goto(obs_pos, down_q), 20)):
        finish('observe_unreachable')
    yield from frames(profile['settle_frames'])



def near_align(motion, args, bar_ctr, psi0, mid_open, td_tcp, td_ik_elbow_up, frames, run):
    """Execute the original vertical pre-high, pre, and down targets."""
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


def grasp_and_lift(motion, args, CF, bar_ctr, psi0, td_tcp, pad_centers_tcp,
                   item_state, p0_item, frames, run, result):
    """Clamp, verify lift, and return the closed pad center for tray insertion."""
    _both = [0]

    def clamp_fn():
        if args.current_scene:
            left_force = sum(v for k, v in CF['f'].items() if k.startswith('Lpad:'))
            right_force = sum(v for k, v in CF['f'].items() if k.startswith('Rpad:'))
            _both[0] = _both[0] + 1 if left_force > 5.0 and right_force > 5.0 else 0
            if _both[0] >= 2:
                current = motion._positions(motion.finger).astype(float).copy()
                phys_cap = min(float(motion.close_threshold), 0.643)
                hold_ = min(phys_cap, float(current[0]) + 0.028)
                ratio_ = (hold_ - float(motion.opened[0])) / max(1e-6, float(motion.closed[0] - motion.opened[0]))
                motion.grip_hold = hold_
                motion._finger_direct(motion.opened + ratio_ * (motion.closed - motion.opened))
                motion._gripping = True
                log(f'양쪽 패드 접촉에서 닫힘 정지(+예압 1.6°): 각도 {math.degrees(current[0]):.2f}°→{math.degrees(hold_):.2f}° · 접촉력 {left_force:.1f}/{right_force:.1f} N')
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

    return mid_closed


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
                           carry_z=.40, carry_speed=float(getattr(motion, 'orbit_joint_speed', 0.95)), carry_blend_m=.06,
                           occupied=task.occupied_slot, occ_bias=.005, no_slot_track=False,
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

    yield from observe_top(motion, rcfg, store_xy, table_z_guess, fwd, down_q, run, frames)

    depth = yield from task.depth()
    if task.op == 'precision_observe':
        yield 'precision_observe'
    points = depth_points_world(depth, stage.GetPrimAtPath(task.camera.cam_prim))
    cv = refine_body(points, store_xy, args.hook_frac)
    z_table = cv['z_table']
    c_bar, u_bar = np.array(cv['bar_center_xy']), np.array(cv['bar_axis_xy'])
    if task.op == 'precision_recognize':
        yield 'precision_recognize'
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
    yield from near_align(motion, args, bar_ctr, psi0, mid_open, td_tcp, td_ik_elbow_up, frames, run)
    if task.op == 'near_align':
        yield 'near_align'
    mid_closed = yield from grasp_and_lift(
        motion, args, CF, bar_ctr, psi0, td_tcp, pad_centers_tcp, item_state, p0_item,
        frames, run, result,
    )

    if task.op == 'grasp':
        task.held.update(item=item_prim, item_rb=rb_item, item_id=slot_name,
                         in_base_tray=False, approach='top', suspended_toolbox=task)
        yield 'grasp'

    yield from insert(task, args, bar_ctr, mid_closed, psi0, td_tcp, item_state, frames, run, result, z_table)


class ToolboxPick(ArmTask):
    """One arm command, driven by RobotArm after each existing physics step."""

    def _plan(self):
        return []

    def __init__(self, *args, world, camera, node=None, occupied_slot=None, **kwargs):
        from shop_config import load_timing

        super().__init__(*args, **kwargs)
        self.world, self.camera, self.node = world, camera, node
        self.occupied_slot = occupied_slot
        self.stage = _stage()
        self.sim_t = [world.current_time]
        self._timing = load_timing()
        self.deadline = time.monotonic() + float(self._timing['pick_place']['toolbox_pick_wall_s'])
        self.contacts = {'f': {}}
        self._subscription = None
        self._sequence = self._execute()
        self.suspended = False
        self.approaching = False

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
        if item.get('reserved_slot'):
            prim = self.stage.GetPrimAtPath(self.item_path)
            bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(
                prim).ComputeAlignedRange()
            if bounds.IsEmpty() or not bounds.Contains(Gf.Vec3d(*map(float, self.cv_world))):
                finish('toolbox_observation_outside_reserved_instance')
        if self.op == 'toolbox_approach':
            self.approaching = True
            try:
                yield from self._approach()
            finally:
                self.approaching = False
            # The point stays in world coordinates while the base moves.
            self.base_p, rotation = world_pose(robot_base_path(self.rcfg))
            self.base_yaw = yaw_quat(rotation)
        self._subscribe_contacts()
        yield from sequence(self, self.cv_world[:2])

    def _approach(self):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from shop_config import load_common, location
        from .mecanum_approach import approach_frames, exclusive_actuation
        from .scan_geometry import approach_goal

        base_path = robot_base_path(self.rcfg)
        position, rotation = world_pose(base_path)
        heading = _quat_to_rotm(rotation)
        yaw = math.atan2(heading[1, 0], heading[0, 0])
        scan_x, scan_y, scan_yaw = location('toolbox_scan')
        profile = load_common('manipulation/observation_profiles.yaml')['profiles']['toolbox_front']
        goal = approach_goal(self.cv_world, scan_yaw, profile['approach_standoff_m'])
        # Reject stale or misclassified seeds outside the surveyed table approach.
        if (math.hypot(position[0] - scan_x, position[1] - scan_y) > 0.35
                or abs(math.remainder(yaw - scan_yaw, math.tau)) > 0.20
                or abs(goal[0] - scan_x) > 1.85
                or not 1.0 <= scan_y - goal[1] <= 2.55):
            finish('toolbox_approach_outside_scan_envelope')
        item = self.cfg['items'][self.arg]
        expected_xy = (item['reserved_xy'] if item.get('reserved_slot')
                       else self.cfg['unified_env']['toolbox_table_items'][self.arg]['xy'])
        slot_error = np.linalg.norm(self.cv_world[:2] - expected_xy)
        if slot_error > 0.40:
            prim_pose = world_pose(self.item_path)
            bound = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(
                self.stage.GetPrimAtPath(self.item_path)).ComputeAlignedRange()
            log(f'{self.rcfg["name"]} {self.arg} scan slot mismatch: cv_base={self.cv_pose} '
                f'cv_world_m={self.cv_world.tolist()} expected_xy_m={list(expected_xy)} '
                f'prim_world_m={None if prim_pose is None else prim_pose[0].tolist()} '
                f'bbox_center_m={None if bound.IsEmpty() else list(bound.GetMidpoint())} '
                f'error_xy_m={slot_error:.3f} base_world_m={position.tolist()} base_yaw_rad={yaw:.3f}')
            finish('toolbox_scan_outside_pick_slot')
        footprint = np.asarray(load_common('safety/navigation.yaml')['footprint_m'])
        laser = world_pose(f'{self.rcfg["prim"]}/chassis_link/RtxLidar')
        if laser is None:
            finish('toolbox_laser_missing')
        laser_xy = (heading.T @ (laser[0] - position))[:2]
        sample = None

        def scan_received(message):
            nonlocal sample
            sample = (message, time.monotonic())

        scan_age_s = float(self._timing['sensor_freshness_s']['toolbox_scan_age_s'])
        scan_wait_s = float(self._timing['sensor_freshness_s']['toolbox_scan_wait_s'])

        def check_scan(current, chassis_rotation):
            if sample is None or time.monotonic() - sample[1] > scan_age_s:
                finish('toolbox_scan_stale')
            message = sample[0]
            ranges = np.asarray(message.ranges)
            angles = message.angle_min + np.arange(ranges.size) * message.angle_increment
            usable = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
            if message.header.frame_id != 'laser' or not np.any(usable):
                finish('toolbox_scan_invalid')
            xy = laser_xy + ranges[usable, None] * np.column_stack((np.cos(angles[usable]), np.sin(angles[usable])))
            remaining = chassis_rotation.T @ np.array([goal[0] - current[0], goal[1] - current[1], 0.0])
            advance = np.clip(remaining[:2], -0.10, 0.10)
            lower = footprint.min(axis=0) + np.minimum(advance, 0)
            upper = footprint.max(axis=0) + np.maximum(advance, 0)
            if np.any(np.all((xy > lower) & (xy < upper), axis=1)):
                finish('toolbox_approach_obstacle')

        subscription = self.node.create_subscription(
            LaserScan, f'/{self.rcfg["name"]}/scan', scan_received, qos_profile_sensor_data)
        try:
            scan_deadline = time.monotonic() + scan_wait_s
            while sample is None and time.monotonic() < scan_deadline:
                yield
            graph = self.stage.GetPrimAtPath(self.rcfg['graph'])
            isolated = self.rcfg.get('standalone_laser_frame') and graph and not graph.IsActive()
            with (nullcontext() if isolated else exclusive_actuation(self.stage, self.rcfg['graph'])):
                yield
                arrived, distance, yaw_error = yield from approach_frames(
                    self.m, base_path, goal, lambda: self.sim_t[0], check_scan=check_scan)
        finally:
            self.node.destroy_subscription(subscription)
        if not arrived:
            finish('toolbox_approach_timeout_unverifiable')
        log(f'near approach complete: error={distance:.3f} m yaw={yaw_error:.3f} rad')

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
        if self.camera is None or not self.camera.prepare_capture():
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

    def resume(self, cid, op):
        self.cid, self.op = cid, op
        self.deadline = time.monotonic() + float(self._timing['pick_place']['toolbox_pick_wall_s'])
        self.suspended = self.done = self.ok = False
        return self

    def step(self, sim_now):
        self.sim_t[0] = sim_now
        try:
            if time.monotonic() >= self.deadline:
                finish('command_deadline')
            if stage := next(self._sequence):
                self.stage_name = stage
                self.suspended = self.done = self.ok = True
        except StopIteration:
            self.done = self.ok = True
        except Exception as exc:
            log(f'{self.arg}: {type(exc).__name__}: {exc}')
            self.done = True
            self.reason = str(exc) if isinstance(exc, GraspFailed) else 'toolbox_pick_unverifiable'
        finally:
            self.contacts['f'].clear()
        if self.done and not self.suspended:
            self.close()
