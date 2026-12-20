"""진열대 품목(전구박스 · 워셔액 · 엔진오일) 위에서 집기 → 로봇 트레이 spare 홈 (Isaac · 프레임 구동).

toolbox_grasp/runtime.py 의 ToolboxPick 과 같은 방식이다: RobotArm 이 물리 스텝마다 task.step() 을 부르면 제너레이터가 한 칸씩 진행한다.
입력은 관제가 주는 cv_pose = (x, y, z, yaw) (로봇 차체 기준 · 품목 윗면 중심 · 긴 변 방향). 스캔 · 주행은 이 작업의 앞단 (시험 스크립트 / 관제).

run_sim 연결 (통합 담당자용 · 3줄):
    if op == 'pick' and arg in RETAIL_ITEMS:
        from retail_grasp.retail_runtime import RetailPick
        self.task = RetailPick(cid, op, arg, self.motion, self.rcfg, self.cfg, self.held, cv_pose=cv_pose, world=self.world, camera=None)
끝나면 held 가 ArmTask 'place tray' 가 이어받는 형식(item · item_rb · item_id · in_base_tray · approach)으로 채워진다.
"""
import math
import re
import time

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from . import retail_plan as rp
from arm_link import (HomeTimer, _quat_to_rotm, _rotm_to_quat, _stage, q_inv, q_mul, q_rot,  # noqa: E402
                      resolve_rigid_body_path, robot_base_path, world_pose, yaw_quat)
from toolbox_grasp.runtime import GraspFailed, ToolboxPick, finish, log as _log  # noqa: E402

RETAIL_ITEMS = rp.RETAIL_ITEMS


def log(msg):
    _log(f'[retail] {msg}')


# ── 장면 ────────────────────────────────────────────────────────────────
def rack_levels(stage, cfg):
    """{level: {'top': 판 윗면 z, 'ceiling': 위 판 아랫면 z 또는 None, 'front_y': 로봇 쪽 앞 가장자리 y, 'x': (lo,hi)}}

    Shelf0 부터 연속으로 있다고 가정하지 않는다. 2층 단일 선반처럼 일부 Shelf 만 있어도
    실제로 존재하는 활성 Shelf 의 index 를 모두 읽고, 천장은 그중 다음 높은 판으로 정한다.
    """
    root = cfg['rack']['root']
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    pattern = cfg['rack']['shelf_pattern'].format(level='{level}')
    regex = re.compile('^' + re.escape(pattern).replace(re.escape('{level}'), r'(\d+)') + '$')
    shelves = {}
    root_prim = stage.GetPrimAtPath(root)
    if root_prim.IsValid():
        for ch in root_prim.GetChildren():
            m = regex.match(ch.GetName())
            if not m or not ch.IsActive():
                continue
            r = cache.ComputeWorldBound(ch).ComputeAlignedRange()
            if r.IsEmpty():
                continue
            shelves[int(m.group(1))] = (np.array(r.GetMin(), float), np.array(r.GetMax(), float))
    sign = 1.0 if str(cfg['rack'].get('approach_side', '+y')).startswith('+') else -1.0
    ordered = sorted(shelves)
    out = {}
    for i, lv in enumerate(ordered):
        lo, hi = shelves[lv]
        above = shelves[ordered[i + 1]] if i + 1 < len(ordered) else None
        out[lv] = {'box': (lo.tolist(), hi.tolist()), 'ceiling_box': None if above is None else (above[0].tolist(), above[1].tolist()),
                   'top': float(hi[2]), 'ceiling': None if above is None else float(above[0][2]),
                   'front_y': float(hi[1] if sign > 0 else lo[1]), 'x': (float(lo[0]), float(hi[0])), 'sign': sign}
    return out


def rack_structure_boxes(stage, cfg):
    """진열대 구조물(판 · 옆판 · 뒷판 등 품목이 아닌 자식 prim)의 월드 AABB 목록. 팔 충돌 검사에 쓴다."""
    import re
    root = cfg['rack']['root']
    pats = [re.compile(v) for v in cfg['rack']['item_prims'].values()]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    out = []
    for ch in stage.GetPrimAtPath(root).GetChildren():
        if not ch.IsActive() or any(pt.match(ch.GetName()) for pt in pats):
            continue
        r = cache.ComputeWorldBound(ch).ComputeAlignedRange()
        if r.IsEmpty():
            continue
        out.append((list(r.GetMin()), list(r.GetMax()), ch.GetName()))
    return out


def prepare_items(stage, cfg, items=RETAIL_ITEMS):
    """정적 충돌체(전구박스 큐브)는 집을 수 있게 세션 레이어에서 강체로 만든다. 원본 USD 는 바뀌지 않는다."""
    from pxr import Sdf
    root = stage.GetPrimAtPath(cfg['rack']['root'])
    made = []
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for child in root.GetChildren():
            if not child.IsActive():
                continue
            for item in items:
                if rp.find_item_prims([child.GetName()], item, cfg) and not child.HasAPI(UsdPhysics.RigidBodyAPI):
                    UsdPhysics.RigidBodyAPI.Apply(child)
                    UsdPhysics.MassAPI.Apply(child).CreateMassAttr(0.3)
                    made.append(child.GetName())
    return made


def resolve_item_prim(stage, cfg, item, center_xyz, z_bottom, max_dist=0.15):
    """CV 중심과 같은 층에서 xy 가 가장 가까운 품목 prim. 계획에는 쓰지 않고 판정 · held 기록용이다.
    층 = z_bottom(CV 가 본 품목 바닥)에 가장 가까운 판 (prim 원점이 바닥인 품목 · 중심인 큐브가 섞여 있어 z 거리로는 비교하지 않는다)."""
    root = cfg['rack']['root']
    names = [c.GetName() for c in stage.GetPrimAtPath(root).GetChildren() if c.IsActive()]
    best = None
    lv_tops = rack_levels(stage, cfg)
    want = min(lv_tops, key=lambda k: abs(lv_tops[k]['top'] - z_bottom))
    for name, info in rp.find_item_prims(names, item, cfg).items():
        if info['level'] != want:
            continue
        path = f'{root}/{name}'
        p = world_pose(resolve_rigid_body_path(path))
        if p is None:
            continue
        d = float(np.linalg.norm(np.asarray(p[0][:2]) - np.asarray(center_xyz[:2])))
        if d <= max_dist and (best is None or d < best[0]):
            best = (d, path, info)
    if best is None:
        raise GraspFailed('item_prim_not_associated')
    return best[1], best[2]


# ── 그리퍼 기하 ─────────────────────────────────────────────────────────
def pad_geometry(stage, rprim, side):
    """toolbox_grasp/runtime.py 와 같은 계산: 패드 충돌 상자 중심 · 축 · 치수."""
    pad = stage.GetPrimAtPath(f'{rprim}/gripper_{side}_inner_finger_pad')
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    box = next(p for p in Usd.PrimRange(pad, Usd.TraverseInstanceProxies())
               if '/collisions/' in str(p.GetPath()) and p.IsA(UsdGeom.Cube) and 'rubber_cap' not in str(p.GetPath()))
    h = float(UsdGeom.Cube(box).GetSizeAttr().Get()) / 2.0
    M = cache.GetLocalToWorldTransform(box)
    C = np.array([list(M.Transform(Gf.Vec3d(sx * h, sy * h, sz * h))) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    other = 'right' if side == 'left' else 'left'
    c_o = np.array(world_pose(f'{rprim}/gripper_{other}_inner_finger_pad')[0])
    c = C.mean(0)
    e = [C[1] - C[0], C[2] - C[0], C[4] - C[0]]
    L = [float(np.linalg.norm(v)) for v in e]
    U = [v / n for v, n in zip(e, L)]
    inward = c_o - c
    i_in = int(np.argmax([abs(float(np.dot(u, inward))) for u in U]))
    rest = [i for i in range(3) if i != i_in]
    gb = world_pose(f'{rprim}/gripper_robotiq_140_base_link') or world_pose(f'{rprim}/gripper_robotiq_base_link')
    i_tip = max(rest, key=lambda i: L[i])
    u_in = U[i_in] * np.sign(float(np.dot(U[i_in], inward)))
    u_tip = U[i_tip] * (1.0 if float(np.dot(U[i_tip], c - np.array(gb[0]))) > 0 else -1.0)
    pp, pq = world_pose(str(pad.GetPath()))
    Rp = _quat_to_rotm(pq)
    return {'pad': pad, 'c_loc': Rp.T @ (c - np.array(pp)), 'L_in': L[i_in], 'L_tip': L[i_tip]}


def pad_center(g):
    pp, pq = world_pose(str(g['pad'].GetPath()))
    return np.array(pp) + _quat_to_rotm(pq) @ g['c_loc']


RUBBER_CAP_M = 0.005          # 기본 테이퍼 캡 손끝 두께 (하위 호환 기본값)


def rubber_cap_m(cfg):
    """패드 안쪽 면 고무 캡 두께. unified_env.robot_hardware 의 실제 캡 설정에서 읽는다.

    taper: cap_layer + cap_taper (기본 2+3=5 mm), flat: cap_layer (2 mm), none: 0 mm.
    시험 장면에서 평면 2 mm 캡을 쓰면 2F-140 순개구 128.5 mm 중 4 mm 만 잃어
    100 mm 전구박스 + 양쪽 12 mm 여유(24 mm)를 통과한다.
    """
    hw = ((cfg or {}).get('unified_env') or {}).get('robot_hardware') or {}
    kind = str(hw.get('pad_cap', 'taper'))
    if kind == 'none':
        return 0.0
    layer = float(hw.get('cap_layer_m', 0.002))
    if kind == 'flat':
        return layer
    return layer + float(hw.get('cap_taper_m', 0.003))


class RetailPick(ToolboxPick):
    """진열대 품목 한 개: 위에서 집기 → 곧게 빼내기 → 로봇 트레이 spare 홈. 끝나면 held 에 트레이 적재 기록."""

    def __init__(self, *args, config=None, **kwargs):
        self.cfg_retail = config or rp.load_config()
        self.collisions = []
        self.finger_touch = set()
        self._collision_sub = None
        super().__init__(*args, **kwargs)

    def _execute(self):
        yield from sequence(self)

    # ToolboxPick 은 모든 예외를 'toolbox_pick_unverifiable' 로 바꾼다 → 진열품은 실패 이유를 그대로 남긴다.
    def step(self, sim_now):
        self.sim_t[0] = sim_now
        try:
            if time.monotonic() >= self.deadline:
                finish('command_deadline')
            next(self._sequence)
        except StopIteration:
            self.done = self.ok = True
        except GraspFailed as exc:
            log(f'{self.arg}: 실패 {exc}')
            self.done, self.reason = True, str(exc)
        except Exception as exc:  # noqa: BLE001
            log(f'{self.arg}: {type(exc).__name__}: {exc}')
            self.done, self.reason = True, 'retail_pick_unverifiable'
        finally:
            self.contacts['f'].clear()
        if self.done:
            self.close()

    def _subscribe_collisions(self, item_path):
        """팔 링크가 진열대 · 다른 물건에 닿으면 기록한다 (손가락 패드 ↔ 대상 품목은 정상)."""
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools, PhysxSchema
        root = self.rcfg['prim']
        rack = self.cfg_retail['rack']['root']
        watched = ('/World/Toolboxes', '/World/items', rack)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for p in Usd.PrimRange(self.stage.GetPrimAtPath(root)):
                if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().startswith(('ur_', 'gripper_', 'd455')):
                    PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0)

        def on_contact(headers, data):
            for h in headers:
                a = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
                b = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
                for link, other in ((a, b), (b, a)):
                    if not link.startswith(root + '/') or not other.startswith(watched):
                        continue
                    name = link[len(root) + 1:]
                    if not name.startswith(('ur_', 'gripper_', 'd455')):
                        continue                                            # 차체 · 받침대 · 트레이 ↔ 품목 접촉은 정상 (적재)
                    target = other == item_path or other.startswith(item_path + '/')
                    finger = 'finger' in link or 'pad' in link or ('/gripper_' in link and 'base_link' not in link)    # 손가락 · 너클은 품목과 닿는 게 정상
                    if target and finger:
                        self.finger_touch.add(name.split('/collisions')[0])
                        continue
                    self.collisions.append(f'{name}<->{other}')
        self._collision_sub = get_physx_simulation_interface().subscribe_contact_report_events(on_contact)

    def close(self):
        super().close()
        self._collision_sub = None


def sequence(task):
    cfg_r = task.cfg_retail
    g = cfg_r['grasp']
    motion, rcfg, stage = task.m, task.rcfg, task.stage
    rprim = rcfg['prim']
    item_id = task.arg
    if item_id not in RETAIL_ITEMS:
        finish('not_a_retail_item')
    if task.held.get('item') or task.attach or not task.pick_to_base_tray:
        finish('physical_pick_unavailable')
    slots = rcfg.get('base_tray_slots', {})
    slot_name = g['slot']
    if not slots.get(slot_name) or world_pose(slots[slot_name]) is None:
        finish('dedicated_slot_missing')

    # ── cv_pose → 월드 ──
    if not task.cv_pose:
        finish('retail_cv_pose_required')
    bp, bq = world_pose(robot_base_path(rcfg))
    cx, cy, cz, cyaw = (float(v) for v in task.cv_pose)
    if not all(math.isfinite(v) for v in (cx, cy, cz, cyaw)):
        finish('retail_cv_pose_invalid')
    c_w = np.array(bp, float) + q_rot(bq, np.array([cx, cy, cz]))
    yaw_long = math.atan2(*(q_rot(yaw_quat(bq), np.array([math.cos(cyaw), math.sin(cyaw), 0.0]))[1::-1]))
    top_z = float(c_w[2])
    prepare_items(stage, cfg_r)
    item_path, info = resolve_item_prim(stage, cfg_r, item_id, c_w, c_w[2] - rp.item_dims(item_id)[2])
    task.item_path = item_path
    rb_item = resolve_rigid_body_path(item_path)
    levels = rack_levels(stage, cfg_r)
    lv = levels[info['level']]
    if info['level'] not in cfg_r['rack']['levels']:
        finish('level_out_of_reach')
    # main 통합(system-v2)에서 확인된 3층 엔진오일 팔뚝 충돌을 보수적으로 막는다.
    if task.op == 'retail_pick' and item_id == 'engine_oil' and info['level'] == 2:
        finish('retail_engine_oil_level3_collision_blocked')
    g = dict(g, **(g.get('level_overrides', {}) or {}).get(info['level'], {}))          # 높은 층은 접근 거리를 줄여야 팔이 닿는다
    cfg_r = dict(cfg_r, grasp=g)
    L, W, H = rp.item_dims(item_id)
    z_bottom = lv['top']
    log(f'{item_id} {item_path} 층 {info["level"]} · CV 중심 {np.round(c_w[:2], 3).tolist()} 윗면 z {top_z:.3f} (판 윗면 {z_bottom:.3f} + 높이 {H:.3f}) · 긴변 yaw {math.degrees(yaw_long):.0f}°')
    if abs(top_z - (z_bottom + H)) > 0.10:
        finish(f'cv_height_mismatch ({top_z:.3f} vs {z_bottom + H:.3f})')

    task._subscribe_contacts()
    task._subscribe_collisions(item_path)
    CF = task.contacts
    sim_t = task.sim_t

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
                dump_links()
                finish(f'collision: {task.collisions[0]} (단계 {name})')
            status = fn()
            if status != 'running':
                return status == 'done'
            yield
        log(f'{name} timed out')
        return False

    def dump_links():
        out = []
        for n_ in ('ur_forearm_link', 'ur_wrist_1_link', 'ur_wrist_2_link', 'ur_wrist_3_link', 'd455_mount_link', 'gripper_robotiq_140_base_link'):
            w_ = world_pose(f'{rprim}/{n_}')
            if w_ is not None:
                out.append(f'{n_[3:-5] if n_.startswith("ur_") else n_}=({w_[0][0]:.2f},{w_[0][1]:.2f},{w_[0][2]:.2f})')
        tp_ = world_pose(rcfg['tcp_prim'])[0]
        log(f'  [충돌 시 링크 월드 위치] TCP=({tp_[0]:.2f},{tp_[1]:.2f},{tp_[2]:.2f}) ' + ' '.join(out) + f' · 진열대 앞 y={lv["front_y"]:.2f} 천장 z={lv["ceiling"]}')

    def item_state():
        p, q = world_pose(rb_item)
        R = _quat_to_rotm(q)
        return np.array(p, float), np.array(q, float), math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))

    if not (yield from run('open', lambda: motion.gripper(False), 10)):
        finish('gripper_open_failed')

    # ── 원거리 관측 정차점(retail_shelf)에서 시작한 경우: 품목 앞 standoff 까지 메카넘 근접 주행 ──
    base_path = robot_base_path(rcfg)
    ap_cfg = cfg_r.get('approach') or {}
    standoff = float((ap_cfg.get('standoff_by_level') or {}).get(info['level'], ap_cfg.get('standoff_m', 1.00)))
    dist_xy = math.hypot(float(c_w[0]) - float(bp[0]), float(c_w[1]) - float(bp[1]))
    retail_origin_goal = None
    if dist_xy > standoff + 0.12:
        from contextlib import nullcontext
        from arm_link import _BASE_TRAY_VIA_Q, _live_world_aabb
        from toolbox_grasp.mecanum_approach import approach_frames, exclusive_actuation
        from toolbox_grasp.scan_geometry import approach_goal

        rot0 = _quat_to_rotm(bq)
        cur_yaw = math.atan2(rot0[1, 0], rot0[0, 0])
        retail_origin_goal = (float(bp[0]), float(bp[1]), float(cur_yaw))
        shelf_yaw = -math.pi / 2.0 if str(cfg_r['rack'].get('approach_side', '+y')) == '+y' else cur_yaw
        goal = list(approach_goal(c_w, shelf_yaw, standoff))
        fwd_shelf = np.array([math.cos(shelf_yaw), math.sin(shelf_yaw)])
        box_base = _live_world_aabb(base_path)
        if box_base is not None:
            front_len = float(
                max(np.dot(c, fwd_shelf) for c in [(x, y) for x in (box_base[0][0], box_base[1][0]) for y in (box_base[0][1], box_base[1][1])])
                - np.dot(np.asarray(bp[:2]), fwd_shelf)
            )
            min_gap = float(ap_cfg.get('min_front_gap_m', 0.15))
            shelf_front = float(np.dot(np.array([0.0, lv['front_y']]), fwd_shelf))
            front_gap = (shelf_front - float(np.dot(np.asarray(goal[:2]), fwd_shelf))) - front_len
            if front_gap < min_gap:
                shift = (min_gap - front_gap) + 0.01
                goal[0] -= float(fwd_shelf[0]) * shift
                goal[1] -= float(fwd_shelf[1]) * shift
        log(f'선반 근접 주행 시작: ({bp[0]:.2f},{bp[1]:.2f}) → ({goal[0]:.2f},{goal[1]:.2f}, yaw={math.degrees(goal[2]):.1f}°)')
        if not (yield from run('drive_home', lambda: motion.goto_joints(_BASE_TRAY_VIA_Q), 30)):
            finish('drive_home_failed')
        graph_path = rcfg.get('graph', '')
        graph = stage.GetPrimAtPath(graph_path) if graph_path else None
        isolated = rcfg.get('standalone_laser_frame') and graph and not graph.IsActive()
        ctx = nullcontext() if (isolated or not graph_path) else exclusive_actuation(stage, graph_path)
        task.approaching = True
        try:
            with ctx:
                yield
                arrived, d_err, y_err = yield from approach_frames(
                    motion, base_path, tuple(goal), lambda: sim_t[0],
                    v_max=float(ap_cfg.get('v_max', 0.35)),
                    pos_tol_m=float(ap_cfg.get('pos_tol_m', 0.04)),
                )
        finally:
            task.approaching = False
        log(f'선반 근접 주행 도착: arrived={arrived} err={d_err:.3f}m yaw={math.degrees(y_err):.1f}°')
        if not arrived:
            finish('approach_drive_timeout')
        yield from frames(10)
        bp, bq = world_pose(base_path)

    # ── 그리퍼 기하: 열린 폭 · 손 길이 ──
    gl, gr = pad_geometry(stage, rprim, 'left'), pad_geometry(stage, rprim, 'right')
    pl, pr = pad_center(gl), pad_center(gr)
    cap_m = rubber_cap_m(getattr(task, 'cfg', {}))
    open_width = float(np.linalg.norm(pr - pl)) - 0.5 * (gl['L_in'] + gr['L_in']) - 2 * cap_m
    g = dict(g, pad_half_len_m=0.5 * max(gl['L_tip'], gr['L_tip']))
    cfg_r = dict(cfg_r, grasp=g)
    p_tcp, q_tcp = world_pose(rcfg['tcp_prim'])
    R_tcp = _quat_to_rotm(q_tcp)
    close_l = R_tcp.T @ (pr - pl)
    close_l /= np.linalg.norm(close_l)
    pg = np.array((world_pose(f'{rprim}/gripper_robotiq_140_base_link') or world_pose(f'{rprim}/gripper_robotiq_base_link'))[0])
    app_l = R_tcp.T @ (np.array(p_tcp) - pg)
    app_l -= np.dot(app_l, close_l) * close_l
    app_l /= np.linalg.norm(app_l)
    mid_open = R_tcp.T @ (0.5 * (pl + pr) - np.array(p_tcp))
    # 손 윗끝 = 접근축 반대 방향으로 가장 먼 링크 원점 + 반지름 여유
    hand_up = 0.0
    for name in ('ur_wrist_3_link', 'ur_wrist_2_link', 'd455_mount_link', 'gripper_robotiq_140_base_link'):
        wp_ = world_pose(f'{rprim}/{name}')
        if wp_ is not None:
            hand_up = max(hand_up, float(np.dot(np.array(wp_[0]) - np.array(p_tcp), -R_tcp @ app_l)))
    hand_up += float(g['hand_radius_margin_m'])
    log(f'그리퍼: 열린 폭 {open_width * 1000:.0f} mm · 패드 길이 {2 * g["pad_half_len_m"] * 1000:.0f} mm · 손 윗끝 TCP+{hand_up:.3f} m')

    try:
        plan = rp.grasp_plan(item_id, yaw_long, open_width_m=open_width, cfg=cfg_r)
    except ValueError as exc:
        finish(str(exc).split(':')[0] if 'item_wider' in str(exc) else f'grasp_plan_failed: {exc}')
    # ── 자세: 수직(θ=0)을 먼저, 천장 틈이 모자라면 손을 로봇 쪽으로 기울인다 (품목은 계속 수직으로 선다) ──
    B_t = np.column_stack([app_l, close_l, np.cross(app_l, close_l)])
    fwd_b = q_rot(yaw_quat(bq), np.array([1.0, 0.0, 0.0]))[:2]
    back = -fwd_b / np.linalg.norm(fwd_b)                         # 품목 → 로봇 (수평)
    ZUP = np.array([0.0, 0.0, 1.0])

    def lean_dir(psi, s_):
        return s_ * np.array([-math.sin(psi), math.cos(psi), 0.0])

    def lean_sign(psi):
        return 1.0 if float(np.dot(lean_dir(psi, 1.0)[:2], back)) >= 0 else -1.0

    def approach_vec(psi, theta, s_):
        return -math.cos(theta) * ZUP - math.sin(theta) * lean_dir(psi, s_)

    def tl_quat(psi, theta, s_):
        aw = approach_vec(psi, theta, s_)
        c_w_ = np.array([math.cos(psi), math.sin(psi), 0.0])
        return _rotm_to_quat(np.column_stack([aw, c_w_, np.cross(aw, c_w_)]) @ B_t.T)

    def tl_tcp(Pmid, psi, theta, s_, mid_l):
        q = tl_quat(psi, theta, s_)
        return np.asarray(Pmid, float) - _quat_to_rotm(q) @ mid_l, q

    grasp_mid = np.array([c_w[0], c_w[1], z_bottom + plan['grasp_h_m']])            # 닫힌 패드 중심
    dz = float(g['td_dz_m'])
    P_lift = grasp_mid + np.array([0, 0, float(g['lift_m'])])
    pad_half = float(g['pad_half_len_m'])
    d_out = rp.retreat_distance(c_w[:2], lv['front_y'], back, L, cfg_r)
    P_out = P_lift + np.append(back * d_out, 0.0)

    # ── 링크 FK: 후보 자세마다 IK 해를 풀고 팔뚝~그리퍼를 캡슐로 만들어 위 · 아래 판과의 실제 간격을 잰다 ──
    frames_ik = set(motion.ik.get_all_frame_names())
    link_frames = ('forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'tool0')
    if not set(link_frames) <= frames_ik:
        finish(f'ik_frames_missing {sorted(set(link_frames) - frames_ik)}')
    from .retail_collision import ArmCollisionModel, box_clearance
    cmodel = ArmCollisionModel(stage, rcfg, motion)
    log(f'팔 충돌 메시 점 수 {cmodel.n_points}')
    struct_ = rack_structure_boxes(stage, cfg_r)
    scene_boxes = [b_ for b_ in (lv['ceiling_box'], lv['box']) if b_ is not None] + [(lo_, hi_) for lo_, hi_, _n in struct_]
    lower_boxes = []
    try:
        _pats = [re.compile(v_) for v_ in cfg_r['rack']['item_prims'].values()]
        _bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        for ch_ in stage.GetPrimAtPath(cfg_r['rack']['root']).GetChildren():
            if not ch_.IsActive() or not any(p_.match(ch_.GetName()) for p_ in _pats) or str(ch_.GetPath()) == item_path:
                continue
            r_ = _bb.ComputeWorldBound(ch_).ComputeAlignedRange()
            if not r_.IsEmpty() and r_.GetMax()[2] < z_bottom - 0.02:
                lower_boxes.append((list(r_.GetMin()), list(r_.GetMax())))
    except Exception as exc:  # noqa: BLE001
        log(f'아래 단 품목 상자 생략: {exc!r}')
    log(f'충돌 검사 대상 진열대 구조물 {[n_ for _l, _h, n_ in struct_]}')

    def chain_clearance(q, aw):
        """실제 충돌 메시 정점(팔뚝~그리퍼) 대 위·아래 판 AABB 의 최소 거리 (음수 = 겹침)."""
        d_, j_ = box_clearance(cmodel.world_points(q), scene_boxes)
        chain_clearance.box = j_
        return d_

    def sane(q):
        """어깨 · 팔꿈치 · 손목1 은 일반 작업 범위 안 (한 바퀴 돌아간 분기 · 팔꿈치 뒤집힘 제외), 손목 2·3 은 ±π."""
        q = np.asarray(q, float)
        return bool(-3.6 <= q[1] <= 0.4 and -3.1 <= q[2] <= 3.1 and -4.5 <= q[3] <= 1.6 and abs(q[4]) <= 4.4 and abs(q[5]) <= 6.1)

    def seed_solutions(pos, quat, theta_deg, q_now, n_seeds=int(g.get('ik_seeds', 150))):
        """무작위 시드(고정 난수)로 첫 자세 IK 해를 많이 모은다. 기울인 손은 해 분기가 다양해 격자 시드로는 못 찾는다."""
        quat = np.asarray(quat, float) / np.linalg.norm(quat)
        motion.ik.set_robot_base_pose(*world_pose(motion.base))
        rng = np.random.default_rng(1234)
        lim = motion.limits[motion.arm]
        out = []
        for _ in range(n_seeds):
            sd = np.array([q_now[0] + rng.normal(0, 0.35), rng.uniform(-3.2, 0.3), rng.uniform(-2.6, 2.8),
                           rng.uniform(-3.8, 1.2), rng.uniform(-2.6, 2.6), rng.uniform(-math.pi, math.pi)])
            sd = np.clip(sd, lim[:, 0] + 1e-3, lim[:, 1] - 1e-3)
            sol, res = motion._solve_local(sd, np.asarray(pos, float), quat, iters=100)
            if res[0] < 0.002 and res[1] < 0.02 and motion._within_limits(motion.arm, sol) and sane(sol):
                if not any(float(np.max(np.abs(sol - o))) < 0.05 for o in out):      # 같은 해 중복 제거
                    out.append(np.asarray(sol, float))
        # 높은 층은 무작위 시드로는 거의 안 풀린다 → Lula IK 를 흔든 초기값으로 여러 번 돌려 해를 더 모은다
        tq_ = q_mul(quat, q_inv(motion.tcp_rotation))
        tp_ = np.asarray(pos, float) - q_rot(tq_, motion.tcp_offset)
        from arm_motion import _GRASP_SEED, _SIDE_FRONT_SEED, _SIDE_REAR_SEED, _REAR_TRAY_SEED
        curated_ = []
        for base_seed in (_SIDE_FRONT_SEED, _GRASP_SEED, _SIDE_REAR_SEED, _REAR_TRAY_SEED):
            for w3 in (0.0, -45.0, 45.0, -90.0, 90.0, 180.0):
                sd_ = np.asarray(base_seed, float).copy()
                sd_[5] = math.radians(w3)
                curated_.append(sd_)
        dbg_ = {'lula': 0, 'ok': 0, 'lim': 0, 'sane': 0}
        seed_solutions.dbg = dbg_
        _last_pump = [time.monotonic()]
        for k_ in range(int(g.get('lula_seeds', 120))):
            if _w_obj is not None and hasattr(_w_obj, 'render') and time.monotonic() - _last_pump[0] > 0.04:
                try:
                    _w_obj.render()
                except Exception:  # noqa: BLE001
                    pass
                _last_pump[0] = time.monotonic()
            if k_ < len(curated_):
                warm = curated_[k_].copy()                                    # arm_motion.can_reach 가 쓰는 검증된 시드
            else:
                warm = curated_[k_ % len(curated_)] + rng.normal(0, 0.25, 6)
            warm = np.clip(warm, lim[:, 0] + 1e-3, lim[:, 1] - 1e-3)
            try:
                sol, ok_l = motion.ik.compute_inverse_kinematics('tool0', tp_, tq_, warm_start=warm, position_tolerance=0.002, orientation_tolerance=0.02)
            except Exception:  # noqa: BLE001
                continue
            dbg_['lula'] += 1
            if not ok_l:
                continue
            dbg_['ok'] += 1
            sol = np.asarray(sol, float)
            dbg_['sol0'] = np.round(np.rad2deg(sol)).astype(int).tolist()
            sol, res = motion._solve_local(sol, np.asarray(pos, float), quat, iters=40)
            dbg_['res'] = (round(res[0], 4), round(res[1], 3))
            dbg_['lim'] += int(bool(motion._within_limits(motion.arm, sol)))
            dbg_['sane'] += int(sane(sol))
            if res[0] < 0.002 and res[1] < 0.02 and motion._within_limits(motion.arm, sol) and sane(sol) \
                    and not any(float(np.max(np.abs(sol - o))) < 0.05 for o in out):
                out.append(np.asarray(sol, float))
        lim_ = motion.limits[motion.arm]
        for k_, sol_ in enumerate(out):                                   # 2π 만큼 같은 자세: 시작에서 더 가까운 쪽 (손목 계열만)
            for j_ in (3, 4, 5):
                for sh_ in (-2 * math.pi, 2 * math.pi):
                    alt_ = sol_[j_] + sh_
                    if lim_[j_, 0] <= alt_ <= lim_[j_, 1] and abs(alt_ - q_now[j_]) < abs(sol_[j_] - q_now[j_]):
                        sol_ = sol_.copy()
                        sol_[j_] = alt_
            out[k_] = sol_
        out = [s_ for s_ in out if float(np.max(np.abs(s_ - q_now))) <= math.radians(float(g['max_joint_travel_deg']))]
        out.sort(key=lambda s_: float(np.max(np.abs(s_ - q_now))))
        return out

    def leg_clear(a_, b_, aw, margin):
        return all(chain_clearance(a_ + (b_ - a_) * t, aw) >= margin for t in np.linspace(0.0, 1.0, 9))

    def find_via(q_a, q_b, aw):
        """q_a → q_b 직선 관절 보간이 판과 겹치면 경유 한 점을 무작위로 찾는다 (고정 난수). 못 찾으면 None."""
        margin = float(g['link_clearance_margin_m'])
        if leg_clear(q_a, q_b, aw, margin):
            return []
        rng_v = np.random.default_rng(77)
        lim_v = motion.limits[motion.arm]
        scale = np.array([0.3, 0.9, 0.9, 0.9, 0.6, 0.6])
        for _ in range(int(g.get('via_tries', 80))):
            q_m = 0.5 * (q_a + q_b) + rng_v.normal(0, 1.0, 6) * scale
            q_m = np.clip(q_m, lim_v[:, 0] + 1e-3, lim_v[:, 1] - 1e-3)
            if sane(q_m) and leg_clear(q_a, q_m, aw, margin) and leg_clear(q_m, q_b, aw, margin) \
                    and float(np.max(np.abs(q_m - q_a))) <= math.radians(float(g['max_joint_travel_deg'])):
                return [q_m]
        return None

    def plan_chain(poses, aw, theta_deg, q_start):
        """pre_out → … → out 까지 연속(앞 해를 시드) 관절해 열과 최소 간격. 분기 점프 · 관절 한계 · 간격 부족이면 None."""
        cmodel.refresh_base()
        seeds_ = seed_solutions(*poses[0], theta_deg, q_start)
        diag = {'seeds': len(seeds_), 'chain_fail': 0, 'min_clr': math.inf, 'dbg': dict(getattr(seed_solutions, 'dbg', {}))}
        plan_chain.last = diag
        # 3층 팔꿈치 가지(J3 부호)는 품목 위치에 따라 안전한 쪽이 다르다:
        # 워셔액(C7, 진열대 오른쪽 끝)은 J3>0 가지가 운반 중 선반 판에 닿고, 엔진오일(C4)은 J3<=0 가지가 운반 시작 때 팔뚝이 쥔 병에 닿는다.
        q3_max = (g.get('q3_max_deg_by_item') or {}).get(item_id, g.get('q3_max_deg'))
        q3_min = (g.get('q3_min_deg_by_item') or {}).get(item_id, g.get('q3_min_deg'))
        _last_cpump = [time.monotonic()]
        for q0 in seeds_[:int(g.get('ik_chains', 40))]:
            if _w_obj is not None and hasattr(_w_obj, 'render') and time.monotonic() - _last_cpump[0] > 0.04:
                try:
                    _w_obj.render()
                except Exception:  # noqa: BLE001
                    pass
                _last_cpump[0] = time.monotonic()
            if q3_max is not None and q0[2] > math.radians(float(q3_max)):
                diag['elbow_skip'] = diag.get('elbow_skip', 0) + 1
                continue
            if q3_min is not None and q0[2] < math.radians(float(q3_min)):
                diag['elbow_skip'] = diag.get('elbow_skip', 0) + 1
                continue
            qs, worst, ok_ = [q0], chain_clearance(q0, aw), True
            wloc = ('pre_out', chain_clearance.box)
            via = find_via(q_start, q0, aw)                                  # 접힌 홈 → pre_out 관절 보간이 판을 통과하면 우회 경유 자세를 찾는다
            if via is None:
                diag['via_fail'] = diag.get('via_fail', 0) + 1
                continue
            for a_, b_ in zip([q_start] + via, via + [q0]):
                for t in np.linspace(0.1, 1.0, 10):
                    c_ = chain_clearance(a_ + (b_ - a_) * t, aw)
                    if c_ < worst:
                        worst, wloc = c_, (f'start→pre_out t={t:.1f}', chain_clearance.box)
            plan_chain.via = via
            for k_pose, (pos_, quat_) in enumerate(poses[1:], 1):
                q_n, res = motion._solve_local(qs[-1], pos_, np.asarray(quat_, float) / np.linalg.norm(quat_), iters=120)
                if res[0] > 0.003 or res[1] > 0.03 or not motion._within_limits(motion.arm, q_n) or not sane(q_n) \
                        or float(np.max(np.abs(q_n - qs[-1]))) > math.radians(60):
                    ok_ = False
                    diag['chain_fail'] += 1
                    diag.setdefault('fail_at', []).append((k_pose, round(res[0], 3), round(res[1], 3), round(float(np.degrees(np.max(np.abs(q_n - qs[-1])))))))
                    break
                for t in (0.5, 1.0):
                    c_ = chain_clearance(qs[-1] + (q_n - qs[-1]) * t, aw)
                    if c_ < worst:
                        worst, wloc = c_, (f'pose{k_pose} t={t}', chain_clearance.box)
                qs.append(np.asarray(q_n, float))
            if ok_:
                if worst < diag['min_clr']:
                    diag['worst_at'] = wloc
                diag['min_clr'] = min(diag['min_clr'], worst)
            if ok_ and worst >= float(g['link_clearance_margin_m']):
                log(f'[진단] 선택 체인 q0={np.round(np.rad2deg(qs[0])).astype(int).tolist()} 끝={np.round(np.rad2deg(qs[-1])).astype(int).tolist()} 최소간격 {worst:.3f}')
                return qs, worst
        return None

    q_start = np.array(motion._positions(motion.arm), float)
    try:
        motion.ik.set_robot_base_pose(*world_pose(motion.base))
        sh_ = np.asarray(motion.ik.compute_forward_kinematics('shoulder_link', q_start)[0], float)
        log(f'어깨 월드 {np.round(sh_, 3).tolist()} · 하강 시작 패드중심까지 {np.linalg.norm(grasp_mid - sh_):.3f} m (수직 {grasp_mid[2] - sh_[2]:+.3f}, 수평 {np.linalg.norm(grasp_mid[:2] - sh_[:2]):.3f})')
    except Exception as exc:  # noqa: BLE001
        log(f'어깨 위치 진단 생략: {exc!r}')
    try:
        dg_ = []
        for deg_ in (0, 45, 60, 75, 85, 90):
            th_ = math.radians(deg_)
            psi_ = plan['closing_yaw']
            s__ = lean_sign(psi_)
            aw_ = approach_vec(psi_, th_, s__)
            Po_ = grasp_mid - aw_ * dz
            pos_d, q_d = tl_tcp(Po_, psi_, th_, s__, mid_open)
            dg_.append((deg_, bool(motion.can_reach(pos_d, q_d))))
        log(f'[진단] Lula can_reach(하강 끝 자세) 기울기별: {dg_}')
    except Exception as exc:  # noqa: BLE001
        log(f'[진단] can_reach 실패 {exc!r}')
    choice, tried = None, []
    L_it, W_it = L, W
    open_width_m_ = float(open_width)
    cands_ = []
    offsets_deg = list(g.get('closing_yaw_offsets_deg', [0]))
    is_square = abs(L_it - W_it) < 0.005
    if is_square and 90 not in offsets_deg:
        offsets_deg = [90] + offsets_deg                                      # 정사각형 품목은 선반과 평행한 좌우 축도 후보에 포함
    for d_deg in offsets_deg:
        d_ = math.radians(d_deg)
        wid = W_it * abs(math.cos(d_)) + L_it * abs(math.sin(d_))              # 닫힘축 방향 품목 폭 (직사각형 투영)
        if wid + 2 * float(g['open_margin_m']) <= open_width_m_:
            cands_ += [plan['closing_yaw'] + d_, plan['closing_yaw'] + d_ + math.pi]
    if is_square:
        # 정사각형(전구박스)은 벽-손가락-박스 대신 옆박스-손가락-박스-손가락-옆박스(선반 평행축)를 우선 선택
        cands_.sort(key=lambda c_: round(abs(math.cos(c_) * float(back[0]) + math.sin(c_) * float(back[1])), 6))
    t_search = time.monotonic()
    for cand in cands_:
        if time.monotonic() - t_search > float(g.get('search_budget_s', 150)):
            tried.append(('search_budget_exceeded',))
            break
        s_ = lean_sign(cand)
        for deg in g['tilt_candidates_deg']:
            th = math.radians(deg)
            aw = approach_vec(cand, th, s_)
            P_open = grasp_mid - aw * dz
            d_pre = max(0.04, (z_bottom + H + float(g['pad_top_margin_m']) + pad_half * math.cos(th) - P_open[2]) / max(1e-3, math.cos(th)))
            d_pre = min(d_pre, float(g.get('pre_dist_max_m', 0.18)))                 # 거의 수평 접근에서는 위로 비켜 내려올 필요가 없다 (패드가 품목 양옆으로 지나감)
            P_pre = P_open - aw * d_pre
            P_mid = 0.5 * (P_pre + P_open)
            for d_o in g.get('approach_out_candidates_m', [float(g['approach_out_m'])]):          # 높은 층은 멀리 물러난 자세가 팔 닿는 거리 밖일 수 있다
                P_pre_out = P_pre + np.append(back * float(d_o), 0.0)
                if motion.can_reach(*tl_tcp(P_pre_out, cand, th, s_, mid_open)):
                    break
            poses = [tl_tcp(P, cand, th, s_, mid_open) for P in (P_pre_out, P_pre, P_mid, P_open, P_lift, P_out)]
            yield  # 다중 로봇 동시 주행 중 /clock 및 heartbeat 단절 방지
            t0_ = time.monotonic()
            res_ = plan_chain(poses, aw, deg, q_start)
            tried.append((round(math.degrees(cand)), deg, None if res_ is None else round(res_[1], 3), dict(plan_chain.last, min_clr=round(plan_chain.last['min_clr'], 3)), round(time.monotonic() - t0_, 1)))
            if res_ is not None:
                poses_out_ = [P_pre_out]
                via_choice_ = list(plan_chain.via)
                choice = (cand, th, s_, aw, P_pre, P_mid, P_open, res_[0], res_[1])
                break
        if choice:
            break
    log(f'접근 후보 (닫힘yaw°, 기울기°, 링크 최소 간격 m 또는 None=불가, 계획 s): {tried}')
    if choice is None:
        finish('ceiling_or_reach_infeasible')
    psi0, theta, s_lean, aw0, P_pre, P_mid, P_open, Q_path, clr = choice
    P_pre_out = poses_out_[0]
    task.pose_choice = {'closing_yaw_deg': math.degrees(psi0), 'tilt_deg': math.degrees(theta), 'link_clearance_m': clr,
                        'joint_path_deg': [np.round(np.rad2deg(q_), 1).tolist() for q_ in Q_path]}
    log(f'접근 자세: 닫힘 yaw {math.degrees(psi0):.0f}° · 손 기울기 {math.degrees(theta):.0f}° · 링크-판 최소 간격 {clr:.3f} m · 하강 시작 패드중심 {np.round(P_pre, 3).tolist()}')
    _, bad = rp.pose_sequence_report([('start', q_start)] + [(f'via{i}', q_) for i, q_ in enumerate(via_choice_)] + [(f'p{i}', q_) for i, q_ in enumerate(Q_path)], 200.0)
    if bad:
        finish(f'approach_joint_jump {bad}')

    def run_joint_polyline(stage_name, q_waypoints, vmax_rad, min_T=1.0):
        qs_ = [np.asarray(motion._positions(motion.arm), float)] + [np.asarray(w_, float) for w_ in q_waypoints]
        segs_ = [float(np.max(np.abs(qs_[i + 1] - qs_[i]))) for i in range(len(qs_) - 1)]
        L_ = sum(segs_)
        if L_ > 1e-6:
            T_ = max(float(min_T), 1.875 * L_ / max(0.1, float(vmax_rad)))
            cum_ = np.concatenate([[0.0], np.cumsum(segs_)])
            t0_ = sim_t[0]
            while sim_t[0] - t0_ < T_:
                if task.collisions:
                    dump_links()
                    finish(f'collision: {task.collisions[0]} (단계 {stage_name})')
                u_ = (sim_t[0] - t0_) / T_
                d_ = L_ * (u_ * u_ * u_ * (10.0 + u_ * (-15.0 + 6.0 * u_)))
                i_ = min(max(int(np.searchsorted(cum_, d_, side='right')) - 1, 0), len(segs_) - 1)
                f_ = 0.0 if segs_[i_] <= 1e-9 else (d_ - cum_[i_]) / segs_[i_]
                q_cmd_ = qs_[i_] + (qs_[i_ + 1] - qs_[i_]) * min(max(f_, 0.0), 1.0)
                motion._plan_to(q_cmd_)
                motion._ik_prev = q_cmd_.copy()
                yield
        t1_ = sim_t[0]
        while sim_t[0] - t1_ < 2.0 and float(np.max(np.abs(np.asarray(motion._positions(motion.arm), float) - qs_[-1]))) > math.radians(0.9):
            if task.collisions:
                dump_links()
                finish(f'collision: {task.collisions[0]} (단계 {stage_name})')
            motion._plan_to(qs_[-1])
            motion._ik_prev = qs_[-1].copy()
            yield
        motion._seg = None

    # 중간 경유점마다 급정지-재출발하면 모바일 베이스가 반동으로 휘청이므로,
    # 1) 홈 → via → pre_out → pre 까지 하나의 연속 C2 5차 다항 궤적으로 부드럽게 뻗고,
    # 2) pre 에서 잠깐 진동을 가라앉힌 뒤 pre → down_mid → down 을 한 번에 차분히 내려간다.
    reach_spd = 0.85 * float(getattr(motion, 'empty_joint_speed', 0.72))
    down_spd = float(getattr(motion, 'carry_joint_speed', 0.38))
    yield from run_joint_polyline('approach_reach', list(via_choice_) + [Q_path[0], Q_path[1]], reach_spd, min_T=1.25)
    yield from frames(36)
    yield from run_joint_polyline('approach_down', [Q_path[2], Q_path[3]], down_spd, min_T=0.85)
    p0_item, _, _ = item_state()
    yield from frames(8)

    # ── 닫기: 양쪽 패드 접촉력 ──
    both = [0]

    def clamp_fn():
        lf = sum(v for k, v in CF['f'].items() if k.startswith('Lpad:'))
        rf = sum(v for k, v in CF['f'].items() if k.startswith('Rpad:'))
        both[0] = both[0] + 1 if lf > g['clamp_force_n'] and rf > g['clamp_force_n'] else 0
        if both[0] >= 2:
            cur = motion._positions(motion.finger).astype(float).copy()
            motion._finger_direct(cur)
            sgn_ = 1.0 if float(motion.closed[0] - motion.opened[0]) >= 0 else -1.0
            hold_ = float(cur[0]) + sgn_ * float(g.get('squeeze_rad', 0.0))          # 접촉 후 조금 더 조여 마찰 예압 확보
            motion.grip_hold = hold_
            ratio_ = (hold_ - float(motion.opened[0])) / max(1e-6, float(motion.closed[0] - motion.opened[0]))
            motion._finger_direct(motion.opened + ratio_ * (motion.closed - motion.opened))
            motion._gripping = True
            log(f'양쪽 패드 접촉에서 닫힘 정지: 접촉력 {lf:.1f}/{rf:.1f} N')
            return 'done'
        r_ = motion.gripper(True)
        return 'fail' if r_ == 'done' else r_

    if not (yield from run('clamp', clamp_fn, 10)):
        finish('clamp_failed')
    yield from frames(15)
    motion._gripping = True
    pl2, pr2 = pad_center(gl), pad_center(gr)
    p_t, q_t = world_pose(rcfg['tcp_prim'])
    mid_closed = _quat_to_rotm(q_t).T @ (0.5 * (pl2 + pr2) - np.array(p_t))

    # ── 곧게 올림 (판 가장자리를 넘길 만큼만 · 천장 틈 안) ──
    pos, q = tl_tcp(P_lift, psi0, theta, s_lean, mid_closed)
    if not (yield from run('lift', lambda: motion.goto(pos, q), 20)):
        tp_, tq_ = world_pose(rcfg['tcp_prim'])
        pe_ = float(np.linalg.norm(np.asarray(tp_) - np.asarray(pos)))
        ang_ = math.degrees(2.0 * math.acos(max(-1.0, min(1.0, abs(float(np.dot(tq_, q / np.linalg.norm(q))))))))
        p_now_, _, t_now_ = item_state()
        q_cur_ = np.round(np.rad2deg(motion._positions(motion.arm)), 1).tolist()
        q_cmd_ = np.round(np.rad2deg(motion._current_cmd()), 1).tolist()
        log(f'[lift진단] pos_err={pe_*1000:.1f}mm ang={ang_:.2f}deg rise={p_now_[2]-p0_item[2]:.3f}m tcp={np.round(tp_,3).tolist()} tgt={np.round(pos,3).tolist()} q_cur={q_cur_} q_cmd={q_cmd_}')
        finish('lift_failed')
    yield from frames(15)
    p_l, _, tilt_l = item_state()
    rise = float(p_l[2] - p0_item[2])
    log(f'lift: 상승 {rise:.3f} m · 기울기 {tilt_l:.1f}°')
    if rise < float(g['lift_check_m']):
        finish('grasp_lift_failed')

    # ── 곧게 빼냄 (로봇 쪽 수평 · 같은 높이 · 같은 손 기울기) ──
    pos, q = tl_tcp(P_out, psi0, theta, s_lean, mid_closed)
    retreat_q_sol = None
    reach_ok = any(motion.can_reach(pos, q) for _ in range(3))
    if not reach_ok:                                     # 전역 IK 가 못 찾아도 현재 자세 또는 검증된 Q_path[5] 에서 이어지는 국소 해가 있으면 통과
        base_ = world_pose(motion.base)
        motion.ik.set_robot_base_pose(*base_)
        qn = np.asarray(q, float) / np.linalg.norm(q)
        for sd_r in (np.array(motion._positions(motion.arm), float), np.asarray(Q_path[-1], float)):
            sol_, res_ = motion._solve_local(sd_r, np.asarray(pos, float), qn, iters=150)
            if res_[0] <= 0.010 and res_[1] <= 0.06 and motion._within_limits(motion.arm, sol_):
                reach_ok = True
                retreat_q_sol = np.asarray(sol_, float)
                break
    if not reach_ok and lv['ceiling'] is None:
        # 천장이 없는 단일 선반은 수평으로 길게 빼지 않고 위쪽 열린 공간으로 짧게 후퇴
        for d_try, dz_try in ((min(d_out, 0.18), 0.06), (min(d_out, 0.10), 0.12), (0.0, 0.15)):
            P_try = P_lift + np.append(back * d_try, dz_try)
            pos_t, q_t = tl_tcp(P_try, psi0, theta, s_lean, mid_closed)
            qn_t = np.asarray(q_t, float) / np.linalg.norm(q_t)
            sol_t, res_t = motion._solve_local(np.array(motion._positions(motion.arm), float), np.asarray(pos_t, float), qn_t, iters=150)
            if res_t[0] <= 0.010 and res_t[1] <= 0.06 and motion._within_limits(motion.arm, sol_t):
                P_out, pos, q = P_try, pos_t, q_t
                retreat_q_sol = np.asarray(sol_t, float)
                reach_ok = True
                log(f'열린 선반 단축 후퇴 적용: 수평 {d_try:.2f} m · 상승 +{dz_try:.2f} m')
                break
    if not reach_ok:
        finish('retreat_unreachable')
    ret_fn = (lambda: motion.goto_joints(retreat_q_sol)) if retreat_q_sol is not None else (lambda: motion.goto(pos, q))
    if not (yield from run('retreat', ret_fn, 20)):
        finish('retreat_failed')
    yield from frames(6)

    # ── 운반: 로봇 트레이 spare 홈 ──
    from coop import robot_hardware as _rh
    sp, sq_ = world_pose(slots[slot_name])
    sp = np.array(sp, float)
    Rs = _quat_to_rotm(sq_)
    slot_x, slot_y = Rs[:, 0], Rs[:, 1]
    slot_depth = float(_rh.TRAY_LAYOUTS['gripper'][slot_name][4])
    P_slot = np.array([sp[0], sp[1], sp[2] + plan['grasp_h_m']])
    z_slot_carry = sp[2] + slot_depth + float(g['carry_clear_m']) + plan['grasp_h_m']
    # 높은 층에서 뺀 품목은 진열대 밖에서 곧게 내려 낮은 높이로 운반한다 (팔을 높이 뻗은 채 한 바퀴 도는 것을 피함)
    z_carry = z_slot_carry if g.get('carry_drop', True) else max(P_out[2], z_slot_carry)
    ur = np.array(world_pose(f'{rprim}/ur_base_link')[0])
    v0, v1 = P_out[:2] - ur[:2], P_slot[:2] - ur[:2]
    phi0, phi1 = math.atan2(v0[1], v0[0]), math.atan2(v1[1], v1[0])
    dphi0 = (phi1 - phi0 + math.pi) % (2 * math.pi) - math.pi
    r0, r1 = np.linalg.norm(v0), np.linalg.norm(v1)
    psi1 = math.atan2(slot_y[1], slot_y[0])
    # 패드는 180° 대칭이지만 기울인 손은 아니다: 홈에서 손이 로봇 중심(UR 베이스) 쪽으로 기우는 쪽을 고른다
    inward = (ur[:2] - P_slot[:2]) / max(1e-9, np.linalg.norm(ur[:2] - P_slot[:2]))
    base_ = world_pose(motion.base)
    motion.ik.set_robot_base_pose(*base_)
    q_meas = np.array(motion._positions(motion.arm), float)
    q_plan_out = np.asarray(Q_path[-1], float)
    from arm_motion import _HOME
    lim0 = motion.limits[motion.arm][0]
    dphi_alt = dphi0 - math.copysign(2 * math.pi, dphi0) if abs(dphi0) > 1e-3 else dphi0
    # 베이스 관절(J0)이 ±360° 한계에 걸리지 않는 공전 방향을 우선 시도하고, 실패하면 반대 방향도 시도
    dphi_cands = [dphi0] if abs(dphi0) <= 1e-3 else sorted(
        [dphi0, dphi_alt],
        key=lambda d_: (not (lim0[0] + 0.08 <= q_meas[0] + d_ <= lim0[1] - 0.08), abs(d_)),
    )

    def build_carry(q_begin, poses_try):
        cmodel.refresh_base()
        if _w_obj is not None and hasattr(_w_obj, 'render'):
            try:
                _w_obj.render()
            except Exception:  # noqa: BLE001
                pass
        qp_ = np.asarray(q_begin, float).copy()
        ch_ = [qp_.copy()]
        for pos_, quat_ in poses_try:
            quat_ = np.asarray(quat_, float) / np.linalg.norm(quat_)
            sol, res = motion._solve_local(qp_, np.asarray(pos_, float), quat_, iters=150)        # 앞 해에서 이어지는 국소 해 (분기 점프 없음)
            if res[0] > 0.010 or res[1] > 0.06 or not motion._within_limits(motion.arm, sol):
                # 큰 스텝으로 다른 가지로 튀었으면 강하게 감쇠시킨 작은 걸음으로 다시 (분기 유지)
                sol, res = motion._solve_local(qp_, np.asarray(pos_, float), quat_, iters=600, lam=0.15)
            if res[0] > 0.010 or res[1] > 0.06 or not motion._within_limits(motion.arm, sol):
                log(f'운반 IK 실패: {len(ch_) - 1}/{len(poses_try)}번째 자세 잔차 위치 {res[0]:.4f} m 방향 {res[1]:.3f} 한계내 {motion._within_limits(motion.arm, sol)} · 직전 해 {np.round(np.rad2deg(qp_)).astype(int).tolist()} · 새 해 {np.round(np.rad2deg(sol)).astype(int).tolist()}')
                return None, -1.0
            qp_ = np.asarray(sol, float)
            ch_.append(qp_.copy())
        # 아래 단 품목(다른 워셔액 · 엔진오일)과 팔 링크의 간격 (집은 품목 제외)
        clr_ = math.inf
        for a_, b_ in zip(ch_[:-1], ch_[1:]):
            for t_ in (0.0, 0.25, 0.5, 0.75, 1.0):
                if lower_boxes:
                    clr_ = min(clr_, box_clearance(cmodel.world_points(a_ + (b_ - a_) * t_), lower_boxes)[0])
        return ch_, clr_

    rng_c = np.random.default_rng(5)
    starts = [('실측', q_meas)]
    if float(np.max(np.abs(q_plan_out - q_meas))) < math.radians(10):
        starts.append(('계획', q_plan_out))
    starts += [(f'섭동{k_}', q_meas + rng_c.normal(0, 0.03, 6)) for k_ in range(12)]      # 국소 IK 가지가 시작 자세에 민감 → 여러 시작으로 가장 짧은 경로를 고른다
    best_, dphi, poses, max_trav_deg = None, dphi0, [], float(g['max_joint_travel_deg'])
    for dphi_try in dphi_cands:
        dyaw0 = ((psi1 - psi0 - dphi_try) + math.pi / 2) % math.pi - math.pi / 2
        dyaw = dyaw0
        if theta > 1e-6:
            opts = sorted((dyaw0 + k * math.pi for k in (-1, 0, 1)), key=abs)
            good = [d_ for d_ in opts if float(np.dot(lean_dir(psi0 + dphi_try + d_, s_lean)[:2], inward)) > 0]
            dyaw = good[0] if good else dyaw0
        log(f'공전 후보 {math.degrees(dphi_try):+.0f}° · 손목 yaw 변화 {math.degrees(dyaw):+.0f}° (기본 {math.degrees(dyaw0):+.0f}°) · 홈에서 손 기울기 방향·중심 내적 {float(np.dot(lean_dir(psi0 + dphi_try + dyaw, s_lean)[:2], inward)):+.2f}')
        n = max(1, int(max(abs(math.degrees(dphi_try)), abs(math.degrees(dphi_try + dyaw))) // 6))
        poses_try = [tl_tcp(np.array([P_out[0], P_out[1], z_carry]), psi0, theta, s_lean, mid_closed)]
        for k in range(1, n + 1):
            f = k / n
            a = phi0 + dphi_try * f
            rr = r0 + (r1 - r0) * f
            poses_try.append(tl_tcp(np.array([ur[0] + rr * math.cos(a), ur[1] + rr * math.sin(a), z_carry]), psi0 + (dphi_try + dyaw) * f, theta, s_lean, mid_closed))
        trav_lim = float(g['max_joint_travel_deg']) if abs(dphi_try - dphi0) < 1e-6 else max(float(g['max_joint_travel_deg']), 235.0)
        cand_best = None
        for tag_, q_b in starts:
            ch_, clr_ = build_carry(q_b, poses_try)
            if ch_ is None:
                continue
            trav_c = float(np.max(rp.joint_path_report(ch_, 1e9)[1]))
            home_c = rp.best_home(_HOME, ch_[-1], motion.limits[motion.arm])
            trav_h = float(np.max(rp.joint_path_report([ch_[-1], home_c], 1e9)[1]))
            score = max(trav_c, trav_h)
            log(f'운반 경로 후보({tag_} 시작): 아래 단 품목 간격 {clr_:.3f} m · 경로 최대 {trav_c:.0f}° · 홈 복귀 최대 {trav_h:.0f}°')
            okc = clr_ >= 0.01 and score <= trav_lim - 5
            key_ = (okc, -trav_h, -trav_c)           # 홈 복귀 이동이 작은(= 손목이 덜 뒤집힌) 가지 우선
            if cand_best is None or key_ > cand_best[2]:
                cand_best = (ch_, clr_, key_)
            if okc and trav_h <= 120:
                break
        if cand_best is not None:
            best_, dphi, poses, max_trav_deg = cand_best, dphi_try, poses_try, trav_lim
            break
    if best_ is None:
        finish('carry_ik_failed')
    chain = best_[0]
    ok_path, travel = rp.joint_path_report(chain, max_trav_deg)
    log(f'운반 경로 {len(chain)}점 · 공전 {math.degrees(dphi):+.0f}° · 관절별 누적 {np.round(travel, 0).tolist()}° (한도 {max_trav_deg:.0f}°)')
    if not ok_path:
        log('운반 관절 경로(°): ' + ' | '.join(str(np.round(np.rad2deg(c_), 0).astype(int).tolist()) for c_ in chain))
        finish('carry_path_too_long')
    if abs(z_carry - P_out[2]) > 0.005 or float(np.max(np.abs(chain[1] - q_meas))) > math.radians(2.0):
        if not (yield from run('carry_up', lambda: motion.goto_joints(chain[1]), 20)):
            finish('carry_up_failed')
    vmax = float(getattr(motion, 'orbit_joint_speed', 0.95))
    seg = [float(np.max(np.abs(chain[i + 1] - chain[i]))) for i in range(1, len(chain) - 1)]
    Ltot = sum(seg)
    if Ltot > 1e-6:
        T = max(0.45, 1.875 * Ltot / vmax)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        t0 = sim_t[0]
        qs = chain[1:]
        while sim_t[0] - t0 < T:
            if task.collisions:
                finish(f'collision: {task.collisions[0]} (단계 carry_orbit)')
            u = (sim_t[0] - t0) / T
            d = Ltot * (u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
            i = min(max(int(np.searchsorted(cum, d, side='right')) - 1, 0), len(seg) - 1)
            f = 0.0 if seg[i] <= 1e-9 else (d - cum[i]) / seg[i]
            motion._plan_to(qs[i] + (qs[i + 1] - qs[i]) * min(max(f, 0.0), 1.0))
            yield
        t1 = sim_t[0]
        while sim_t[0] - t1 < 2.0 and float(np.max(np.abs(np.array(motion._positions(motion.arm)) - qs[-1]))) > math.radians(1.5):
            motion._plan_to(qs[-1])
            yield
    p_c, _, _ = item_state()
    if p_c[2] < z_carry - plan['grasp_h_m'] - 0.25:
        finish('dropped_during_carry')

    # 쥔 품목 중심·높이가 패드 중심과 다를 수 있다(CV 오차 · 핑거 원호 하강 · 미세 미끄러짐) → 실측 어긋남만큼 xy와 높이를 모두 보정한다
    origin_off = float(p0_item[2] - z_bottom)
    p_item_c, _, tilt_orbit = item_state()
    pad_mid_now = 0.5 * (pad_center(gl) + pad_center(gr))
    held_off = np.array([p_item_c[0] - pad_mid_now[0], p_item_c[1] - pad_mid_now[1], 0.0])
    live_grasp_h = float(np.clip(
        pad_mid_now[2] - (float(p_item_c[2]) - origin_off),
        plan['grasp_h_m'] - 0.04,
        plan['grasp_h_m'] + 0.05,
    ))
    log(f'쥔 품목 중심 − 패드 중심 (월드 xy) {np.round(held_off[:2], 3).tolist()} · 실측 파지높이 {live_grasp_h:.3f} m (계획 {plan["grasp_h_m"]:.3f} m, 공전후 기울기 {tilt_orbit:.1f}°) → 홈 위치 보정')
    P_slot = np.array([sp[0] - held_off[0], sp[1] - held_off[1], sp[2] + live_grasp_h])
    off = [np.zeros(3)]
    for name, P, to in (('slot_above', P_slot + np.array([0, 0, slot_depth + 0.05]), 20), ('slot_down', P_slot + np.array([0, 0, 0.002]), 12)):
        started = [False]

        def slot_fn(name=name, P=P, started=started):
            if not started[0]:                    # 홈 실시간 위치 보정은 단계 시작에 한 번 (toolbox 시험의 알려진 사항)
                off[0] = np.array(world_pose(slots[slot_name])[0], float) - sp
                off[0][2] = 0.0
                started[0] = True
            if name == 'slot_down':
                p_now, _, _ = item_state()
                bottom_z = float(p_now[2]) - origin_off
                slot_z_now = float(world_pose(slots[slot_name])[0][2])
                if bottom_z <= slot_z_now + 0.003:
                    motion._plan_to(motion._positions(motion.arm))
                    motion._seg = None
                    log(f'{item_id}: spare 홈 바닥 접촉 감지 (바닥 z={bottom_z:.4f}, 홈 {slot_z_now:.4f})')
                    return 'done'
            pos_, q_ = tl_tcp(P + off[0], psi0 + dphi + dyaw, theta, s_lean, mid_closed)
            c_spd = getattr(motion, 'touchdown_cart_speed', None) if name == 'slot_down' else None
            return motion.goto(pos_, q_, cart_speed=c_spd)

        if not (yield from run(name, slot_fn, to)):
            finish(f'{name}_failed')
        yield from frames(24 if name == 'slot_above' else 12)
        p_c, _, t_c = item_state()
        if p_c[2] < P[2] - live_grasp_h - 0.25:
            finish(f'dropped_during_{name}')
    yield from frames(10)
    sep_before = float(np.linalg.norm(pad_center(gr) - pad_center(gl)))
    if not (yield from run('release', lambda: motion.gripper(False), 10)):
        finish('release_failed')
    yield from frames(8)
    log(f'패드 간격 {sep_before * 1000:.0f} → {float(np.linalg.norm(pad_center(gr) - pad_center(gl))) * 1000:.0f} mm (처음 열림 기준 {float(np.linalg.norm(pr - pl)) * 1000:.0f} mm)')
    yield from frames(10)
    motion._gripping = False
    p_rel, q_rel = world_pose(rcfg['tcp_prim'])
    task.finger_touch.clear()
    p_before, _, _ = item_state()
    log(f'릴리스 직후 품목 {np.round(p_before, 3).tolist()} (슬롯 {np.round(world_pose(slots[slot_name])[0], 3).tolist()})')
    # 손 몸체는 품목 옆(기울인 쪽)에 있다 → 품목에서 멀어지는 쪽 = 접근축 반대 방향의 수평 성분(기울임 방향)으로 먼저 빠진다
    ra_ = -_quat_to_rotm(q_rel) @ app_l
    retreat_dir = ra_ / np.linalg.norm(ra_)
    h_ = np.array([retreat_dir[0], retreat_dir[1], 0.0])
    if g.get('retreat_mode', 'side') == 'side' and np.linalg.norm(h_) > 0.3:
        retreat_dir = h_ / np.linalg.norm(h_)                             # 'axis' 모드는 들어간 길 그대로(접근축 반대) 빠진다
    log(f'후퇴 방향 {np.round(retreat_dir, 2).tolist()}')
    # 열린 패드 사이에서 품목이 한쪽 패드에 붙어 있으면 위로 빼낼 때 끌려 올라온다 → 닫힘축 방향으로 어긋난 만큼 손을 옮겨 가운데로 맞춘다
    pl_n, pr_n = pad_center(gl), pad_center(gr)
    c_dir = np.array([(pr_n - pl_n)[0], (pr_n - pl_n)[1], 0.0])
    c_dir /= max(1e-9, np.linalg.norm(c_dir))
    mid_n = 0.5 * (pl_n + pr_n)
    p_it, _, _ = item_state()
    delta_c = float(np.dot(np.array([p_it[0] - mid_n[0], p_it[1] - mid_n[1], 0.0]), c_dir))
    log(f'패드 중심 대비 품목 치우침 {delta_c * 1000:.1f} mm (닫힘축) → 손 가운데 맞춤')
    if abs(delta_c) > 0.002:
        if not (yield from run('center_hand', lambda: motion.goto(np.array(p_rel, float) + c_dir * delta_c, np.array(q_rel, float)), 10)):
            finish('center_hand_failed')
        p_rel = world_pose(rcfg['tcp_prim'])[0]
        yield from frames(6)
    side_len = 0.5 * max(L, W) + pad_half + float(g.get('retreat_side_margin_m', 0.04))          # 패드가 품목 긴 변을 완전히 벗어날 때까지 옆으로 뺀다
    log(f'옆으로 후퇴 {side_len:.3f} m')
    side_pt = np.array(p_rel, float) + retreat_dir * side_len
    pad_force_max = [0.0, 0.0]

    def goto_logged(pt_):
        pad_force_max[0] = max(pad_force_max[0], sum(v for k, v in CF['f'].items() if k.startswith('Lpad:')))
        pad_force_max[1] = max(pad_force_max[1], sum(v for k, v in CF['f'].items() if k.startswith('Rpad:')))
        return motion.goto(pt_, np.array(q_rel, float))

    steps_ = (('retreat_side', side_pt), ('retreat_up', side_pt + np.array([0, 0, 0.25])))
    if g.get('retreat_mode', 'side') == 'up':                                    # 옆 후퇴 없이 곧게 위로
        steps_ = (('retreat_up', np.array(p_rel, float) + np.array([0, 0, 0.25])),)
    for name_, pt_ in steps_:
        pad_force_max[:] = [0.0, 0.0]
        if not (yield from run(name_, lambda pt_=pt_: goto_logged(pt_), 15)):
            finish('retreat_failed')
        log(f'  {name_} 중 패드-품목 최대 접촉력 L {pad_force_max[0]:.1f} / R {pad_force_max[1]:.1f} N')
        p_k, _, t_k = item_state()
        log(f'  {name_}: 품목 이동 {np.round(p_k - p_before, 3).tolist()} 기울기 {t_k:.1f}° · 손가락 접촉 {sorted(task.finger_touch)}')
        task.finger_touch.clear()
    origin_off = float(p0_item[2] - z_bottom)                     # 품목 원점 높이 (병류는 바닥, 상자류는 중심)
    yield from frames(24)
    pf, _, tilt = item_state()
    live = np.array(world_pose(slots[slot_name])[0])
    size_xy = max(L, W) / 2
    lay_ = _rh.TRAY_LAYOUTS['gripper'][slot_name]
    hx_, hy_ = (0.5 * max(abs(lay_[1] - lay_[0]), abs(lay_[3] - lay_[2])), 0.5 * min(abs(lay_[1] - lay_[0]), abs(lay_[3] - lay_[2])))        # 홈 반 크기 (슬롯 prim 축 기준)
    dxy_ = pf[:2] - live[:2]
    if abs(float(np.dot(dxy_, slot_x[:2]))) > hx_ - 0.02 or abs(float(np.dot(dxy_, slot_y[:2]))) > hy_ - 0.02 \
            or tilt > 10.0 or abs(pf[2] - live[2] - origin_off) > 0.06:
        finish(f'not_seated (xy {np.round((pf - live)[:2], 3).tolist()} dz {pf[2] - live[2]:.3f} (기대 {origin_off:.3f}) 기울기 {tilt:.1f}°)')
    # ── 주행용 접은 자세로 복귀 (Nav2 이동 · 후속 place 가 홈에서 시작). 관절 이동량 기록 ──
    q_end = np.array(motion._positions(motion.arm), float)
    from arm_link import _BASE_TRAY_VIA_Q
    from arm_motion import _HOME
    margin_h = float(g['link_clearance_margin_m'])
    home_eq = rp.best_home(_HOME, q_end, motion.limits[motion.arm])
    via_h = find_via(q_end, home_eq, aw0) if chain_clearance(home_eq, aw0) >= margin_h else None
    if via_h is not None:
        home_seq = list(via_h) + [home_eq]
    else:
        safe_q = rp.best_home(_BASE_TRAY_VIA_Q, q_end, motion.limits[motion.arm])
        via_s = find_via(q_end, safe_q, aw0)
        home_seq = (list(via_s) if via_s is not None else []) + [safe_q]
        log('홈 복귀 직선 경로가 선반에 가까워 뒤쪽 안전 자세(_BASE_TRAY_VIA_Q)로 복귀')
    ok_home, trav_home = rp.joint_path_report([q_end] + home_seq, float(g['max_joint_travel_deg']))
    log(f'홈 복귀 관절 이동량 {np.round(trav_home, 0).tolist()}° (한도 {g["max_joint_travel_deg"]}°)')
    if not ok_home:
        finish('home_path_too_long')
    for idx_h, q_h in enumerate(home_seq):
        step_name = 'home' if idx_h == len(home_seq) - 1 else f'home_via{idx_h}'
        if not (yield from run(step_name, lambda q_h=q_h: motion.goto_joints(q_h), 40)):
            finish(f'{step_name}_failed')
    if retail_origin_goal is not None:
        from contextlib import nullcontext
        from toolbox_grasp.mecanum_approach import approach_frames, exclusive_actuation

        graph_path = rcfg.get('graph', '')
        graph = stage.GetPrimAtPath(graph_path) if graph_path else None
        isolated = rcfg.get('standalone_laser_frame') and graph and not graph.IsActive()
        ctx = nullcontext() if (isolated or not graph_path) else exclusive_actuation(stage, graph_path)
        log(f'선반 후퇴 복귀 시작: → ({retail_origin_goal[0]:.2f},{retail_origin_goal[1]:.2f})')
        task.approaching = True
        try:
            with ctx:
                yield
                arrived_ret, d_ret, _ = yield from approach_frames(
                    motion, base_path, retail_origin_goal, lambda: sim_t[0],
                    v_max=float(ap_cfg.get('v_max', 0.35)),
                    pos_tol_m=0.06,
                )
        finally:
            task.approaching = False
        log(f'선반 후퇴 복귀 완료: arrived={arrived_ret} err={d_ret:.3f}m')
        if not arrived_ret:
            finish('retreat_drive_timeout')
        bp, bq = world_pose(base_path)
    base_inv = q_inv(yaw_quat(bq))
    task.held.update(item=item_path, item_rb=rb_item, item_id=item_id, in_base_tray=True, approach='top')
    log(f'{item_id}: spare 홈 안착 xy {np.round((pf - live)[:2], 3).tolist()} 기울기 {tilt:.1f}° · 충돌 기록 {len(task.collisions)}건')
