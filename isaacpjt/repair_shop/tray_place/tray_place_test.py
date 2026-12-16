#!/usr/bin/env python3
"""작업자 트레이 스캔 배치 시험 (Isaac Sim 5.1 · ROS 없음) — 가져오는 과정은 생략하고 '트레이에 두는 로직'만 본다.

로봇을 작업자 트레이 앞에 세우고, 트레이에 장애물(공구상자·박스·기타 물체)을 미리 올려 둔 뒤
실제 arm_link.ArmTask('place tray') 의 스캔 단계를 그대로 실행한다: 스캔 자세 → 손목 깊이 → 점유 격자 → 빈 자리.
결과는 result.json 의 verdict 와 로그 'RESULT:' 줄로 본다 (Isaac python.sh 는 실패해도 종료코드 0).

  ISAAC=~/isaacsim ./run.sh --out /tmp/tp1 --scenario beside --gui            # 스캔·자리 결정만 (기본)
  ISAAC=~/isaacsim ./run.sh --out /tmp/tp1 --scenario mixed --gui --place     # 이어서 실제 내려놓기까지

시나리오(트레이 위 장애물 · 실제 에셋만): empty · beside(미리 둔 공구상자) · boxes(박스 L/S + 공구상자) · retail(진열 3종 + 공구상자) · mixed
"""
import argparse
import json
import os
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--scenario', default='beside', choices=['empty', 'beside', 'boxes', 'retail', 'mixed', 'far'])
ap.add_argument('--item', default='toolbox_A', choices=['toolbox_A', 'toolbox_B'], help='로봇 트레이 홈에 실려 있다고 가정할 공구상자')
ap.add_argument('--place', action='store_true', help='스캔 뒤 실제 집기·내려놓기까지 실행 (기본은 스캔·자리 결정만)')
ap.add_argument('--gui', action='store_true')
ap.add_argument('--base-pose', type=float, nargs=3, default=[2.93, 2.57, math.pi], metavar=('X', 'Y', 'YAW'), help='트레이 앞 로봇 정차 pose')
ap.add_argument('--scan-dist', type=float, default=None, help='스캔 카메라의 트레이 중심 기준 수평 거리 (m)')
ap.add_argument('--scan-tilt', type=float, default=None, help='스캔 시선 각 (deg)')
ap.add_argument('--skip-drift-guard', action='store_true', help='기존 로봇 트레이 드리프트 가드를 건너뜀 (정차 위치를 옮긴 일반화 시험용)')
ap.add_argument('--timeout', type=float, default=240.0)
ap.add_argument('--hold', type=float, default=0.0, help='GUI: 결과 표시 후 이 시간(wall s) 더 열어 둠')
args, kit_args = ap.parse_known_args()
kit_args.append('--/app/useFabricSceneDelegate=false')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': not args.gui, 'extra_args': kit_args})

import numpy as np  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from spawn import load_config, spawn_world  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
LOG = open(OUT / 'log.txt', 'w', encoding='utf-8')


def log(msg):
    line = f'[tray_place] {msg}'
    print(line, flush=True)
    LOG.write(line + '\n')
    LOG.flush()


cfg = load_config()
cfg['grasp_mode'] = 'physics'
if args.scan_dist is not None:
    cfg['arm']['tray_scan_dist_h'] = args.scan_dist
if args.scan_tilt is not None:
    cfg['arm']['tray_scan_tilt_deg'] = args.scan_tilt
for v in cfg.values():                        # 책상 위 공구상자는 쓰지 않는다
    if isinstance(v, dict) and 'toolbox_table_items' in v:
        v['toolbox_table_items'] = {}
        v['tool_table_set'] = 'toolbox'
    if isinstance(v, dict) and isinstance(v.get('robot_hardware'), dict):
        v['robot_hardware']['pedestal'] = 'tray'
r1 = next(r for r in cfg['robots'] if r['name'] == 'robot1')
cfg['robots'] = [r1]
cfg['spawn_from_config'] = True
cfg['build_graphs'] = False
orig_spawn = list(r1['spawn'])
source = Usd.Stage.Open(str(SHOP / cfg['env_usd']))
m0 = UsdGeom.Xformable(source.GetPrimAtPath(r1['prim'])).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
d0 = m0.TransformDir(Gf.Vec3d(1, 0, 0))
orig_spawn = [float(m0.ExtractTranslation()[0]), float(m0.ExtractTranslation()[1]), math.atan2(d0[1], d0[0])]

world = spawn_world(cfg)
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402
stage = get_current_stage()
from clone_spawn import _spawn_matrix  # noqa: E402
rcfg = cfg['robots'][0]
_rp = stage.GetPrimAtPath(rcfg['prim'])
_local = UsdGeom.Xformable(_rp).GetLocalTransformation()
new_spawn = [float(v) for v in args.base_pose]
UsdGeom.Xformable(_rp).MakeMatrixXform().Set(_local * _spawn_matrix(orig_spawn).GetInverse() * _spawn_matrix(new_spawn))
rcfg['spawn'] = new_spawn

from arm_link import (ArmTask, _live_world_aabb, _mesh_center_and_z_bounds_world, _rotm_to_quat, _quat_to_rotm, q_inv, q_mul, q_rot, resolve_rigid_body_path,  # noqa: E402
                      robot_base_path, world_pose)
from arm_motion import SmoothArmMotion  # noqa: E402
from shop_config import asset_path  # noqa: E402
from unified_env import spawn_dynamic_item  # noqa: E402

TABLE_Z = float(cfg.get('tray_surface_height', 0.45))
base = world_pose(robot_base_path(rcfg))
yaw_r = new_spawn[2]
fwd = np.array([math.cos(yaw_r), math.sin(yaw_r)])
left = np.array([-fwd[1], fwd[0]])
nominal = np.array(base[0][:2]) + fwd * float(cfg['place_targets']['tray']['offset'][0])
_cb = _live_world_aabb(f'{rcfg["prim"]}/chassis_link')
log(f'차체 AABB {None if _cb is None else (np.round(_cb[0], 2).tolist(), np.round(_cb[1], 2).tolist())}')
log(f'로봇 base {np.round(base[0], 3).tolist()} · 기본 놓을 곳(고정 좌표) {np.round(nominal, 3).tolist()}')
TRAY_TOP = '/World/Tray1/Top'
for name in ('Tray1', 'Tray2'):
    box = _live_world_aabb(f'/World/{name}/Top')
    if box is not None and box[0][0] - 0.05 <= nominal[0] <= box[1][0] + 0.05 and box[0][1] - 0.05 <= nominal[1] <= box[1][1] + 0.05:
        TRAY_TOP = f'/World/{name}/Top'
    if box is not None:
        log(f'{name}/Top AABB lo={np.round(box[0], 3).tolist()} hi={np.round(box[1], 3).tolist()}')

# ── 장애물 (트레이 위) ─────────────────────────────────────────────────
OBST = []          # {'name', 'prim', 'kind'}


def at(f, l):
    """기본 놓을 곳 기준 앞 f · 왼쪽 l (m) → world xy"""
    return nominal + fwd * f + left * l


def add_toolbox(name, nm, xy, yaw_deg):
    prim = f'/World/items/obst_{name}'
    spawn_dynamic_item(stage, prim, str(asset_path(nm)), (float(xy[0]), float(xy[1])), TABLE_Z, yaw_deg=yaw_deg, mass_kg=0.8)
    OBST.append({'name': name, 'prim': prim, 'kind': nm})


def add_clone(name, src, xy, yaw_deg=0.0):
    """장면 안의 실제 prim(흡착 박스 · 진열 품목)을 트레이 위에 복제한다. 복제본 바닥이 트레이 윗면에 닿도록 높이를 맞춘다."""
    from pxr import Sdf
    root = f'/World/items/obst_{name}'
    wrapper = UsdGeom.Xform.Define(stage, root)
    layer = stage.GetEditTarget().GetLayer()
    if not stage.GetPrimAtPath(src).IsValid():
        raise SystemExit(f'장면에 {src} 가 없음')
    Sdf.CopySpec(layer, Sdf.Path(src), layer, Sdf.Path(f'{root}/src'))
    xf = UsdGeom.Xformable(wrapper.GetPrim())
    t_op = xf.AddTranslateOp()
    xf.AddRotateZOp().Set(float(yaw_deg))
    t_op.Set(Gf.Vec3d(0, 0, 0))
    rng = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(wrapper.GetPrim()).ComputeAlignedRange()
    c, lo = rng.GetMidpoint(), rng.GetMin()
    t_op.Set(Gf.Vec3d(float(xy[0]) - c[0], float(xy[1]) - c[1], TABLE_Z + 0.002 - lo[2]))
    OBST.append({'name': name, 'prim': root, 'kind': src})


def add_asset(name, asset, xy, yaw_deg=0.0):
    prim = f'/World/items/obst_{name}'
    spawn_dynamic_item(stage, prim, str(asset_path(asset)), (float(xy[0]), float(xy[1])), TABLE_Z, yaw_deg=yaw_deg, mass_kg=0.5)
    OBST.append({'name': name, 'prim': prim, 'kind': asset})


SRC = {'box_l': '/World/LargeWarehouse/StockBox_1_1_1_L', 'box_s': '/World/LargeWarehouse/StockBox_1_1_4_S',
       'bulb': next((str(c.GetPath()) for c in stage.GetPrimAtPath('/World/PartsRack').GetChildren() if c.GetName().startswith('Box_')), '/World/PartsRack/BulbBox')}   # 진열대 전구 상자 (assets.yaml: Box_*)
log(f'전구 상자 원본 prim: {SRC["bulb"]}')
yaw_x = math.degrees(yaw_r)                    # 긴 변이 트레이 앞뒤(x) 방향
# 에셋은 요청된 것만 쓴다: 공구상자 A/B · 흡착 박스 2종(L/S) · 진열대 3종(전구 상자 · 엔진오일 · 와셔액). 좌표는 world (x 1.3~1.9 · y 2.25~2.95)
if args.scenario == 'beside':
    add_asset('toolbox_B', 'toolbox_B', at(0.0, 0.0), yaw_x)                       # 미리 둔 공구상자가 기본 자리를 막음
elif args.scenario == 'boxes':        # 작은 박스가 기본 자리를 막고, 큰 박스 · 공구상자가 다른 곳을 채움
    add_clone('box_s', SRC['box_s'], tuple(nominal + np.array([0.0, 0.06])))    # 기본 자리를 가리되 한쪽에 5 cm 여유 구역이 남게 살짝 비킴
    add_clone('box_l', SRC['box_l'], (1.40, 2.45))
    add_asset('toolbox_B', 'toolbox_B', (1.85, 2.90), yaw_x)
elif args.scenario == 'retail':       # 엔진오일이 기본 자리를 막고, 진열 3종 + 공구상자가 주변을 채움
    add_asset('engine_oil', 'engine_oil', tuple(nominal))
    add_clone('bulb', SRC['bulb'], (1.60, 2.45))
    add_asset('washer_fluid', 'washer_fluid', (1.60, 2.85))
    add_asset('toolbox_B', 'toolbox_B', (1.87, 2.30), yaw_x)
elif args.scenario == 'mixed':        # 미리 둔 공구상자가 기본 자리를 막고, 박스 · 진열 품목이 주변을 채움
    add_asset('toolbox_B', 'toolbox_B', tuple(nominal + np.array([0.0, -0.06])), yaw_x)
    add_clone('box_l', SRC['box_l'], (1.40, 2.45))
    add_asset('engine_oil', 'engine_oil', (1.62, 2.88))
    add_asset('washer_fluid', 'washer_fluid', (1.90, 2.30))
elif args.scenario == 'far':          # 로봇 쪽 자리를 낮은 박스(S) 3개로 막아 먼 자리만 남김 → 들고 앞으로 이동해서 놓아야 함
    for i, y in enumerate((2.34, 2.56, 2.78)):
        add_clone(f'box_s{i + 1}', SRC['box_s'], (1.97, y))
    add_asset('toolbox_B', 'toolbox_B', (1.55, 2.30), yaw_x)
log(f'장애물: {[o["name"] for o in OBST]}')

# ── 로봇 트레이 홈에 실려 있는 공구상자 (가져오는 과정 생략) ─────────────────
slots = rcfg.get('base_tray_slots') or {}
if args.item not in slots:
    log(f'ERROR 홈 {args.item} 없음 ({list(slots)})')
    app.close()
    sys.exit(2)
sp, sq = world_pose(slots[args.item])
sx = _quat_to_rotm(sq)[:2, 0]
slot_yaw = math.degrees(math.atan2(sx[1], sx[0]))
icfg = None
for v in cfg.values():
    if isinstance(v, dict):
        for k in ('toolbox_table_items', 'tool_table_items'):
            pass
ITEM_PRIM = '/World/items/held_toolbox'
info = spawn_dynamic_item(stage, ITEM_PRIM, str(asset_path(args.item)), (float(sp[0]), float(sp[1])), float(sp[2]) + 0.002,
                          yaw_deg=slot_yaw, mass_kg=0.8)
log(f'로봇 트레이 홈 {args.item} 적재: {info}')

motion = SmoothArmMotion(world, rcfg, cfg)
PHYS_DT = 1.0 / 240.0
sim_t = [0.0]
GUI_N = [0]


def step(n=1, render=False):
    for _ in range(n):
        if render:
            world.step(render=True)         # 스캔 단계: 렌더 프로덕트가 채워지도록 렌더링
        elif args.gui:
            world.step(render=False)
            GUI_N[0] += 1
            if GUI_N[0] % 8 == 0:
                world.render()
        else:
            world.step(render=False)
        sim_t[0] += PHYS_DT


motion.attach_physics(world)
world.reset()
if args.gui:
    from isaacsim.core.utils.viewports import set_camera_view
    _tb = _live_world_aabb(TRAY_TOP)
    _c = (_tb[0] + _tb[1]) / 2
    set_camera_view(eye=[float(_c[0] + 0.9), float(_c[1] - 1.9), 2.1], target=[float(_c[0] + 0.4), float(_c[1]), 0.6])
step(480)          # 정착 (옮긴 정차 위치에서는 차체가 몇 cm 자리를 잡는다)
base = world_pose(robot_base_path(rcfg))      # 정착 뒤 기준을 다시 읽는다

box_aabb = _live_world_aabb(ITEM_PRIM)
height = float(box_aabb[1][2] - box_aabb[0][2])
bp = np.array(base[0])
rb = resolve_rigid_body_path(ITEM_PRIM)
held = {'item': ITEM_PRIM, 'item_rb': rb, 'in_base_tray': True, 'item_id': args.item, 'approach': 'top'}
qr = q_inv(np.array(base[1]))
ic = world_pose(rb)
# 로봇 트레이 홈에서 몸통을 집는 자세 (PR #111 의 위에서 집기와 같은 규칙): 접근축 = 아래, 닫힘축 = 상자 긴 변에 수직, 패드 중간점 = 윗면 -50 mm
_p_t, _q_t = world_pose(rcfg['tcp_prim'])
_R_t = _quat_to_rotm(_q_t)
_pl = np.array(world_pose(f'{rcfg["prim"]}/gripper_left_inner_finger_pad')[0])
_pr = np.array(world_pose(f'{rcfg["prim"]}/gripper_right_inner_finger_pad')[0])
_pg = np.array(world_pose(f'{rcfg["prim"]}/gripper_robotiq_140_base_link')[0])
_close = _R_t.T @ (_pr - _pl)
_close /= np.linalg.norm(_close)
_app = _R_t.T @ (np.array(_p_t) - _pg)
_app -= np.dot(_app, _close) * _close
_app /= np.linalg.norm(_app)
_B = np.column_stack([_app, _close, np.cross(_app, _close)])
_mid_tcp = _R_t.T @ (0.5 * (_pl + _pr) - np.array(_p_t))
_u = np.array([sx[0], sx[1]]) / np.linalg.norm(sx)                  # 상자 긴 변 (홈 x 축)
_nb = np.array([-_u[1], _u[0]])
_psi_now = math.atan2(*(_R_t @ (_pr - _pl))[[1, 0]])
_cands = [math.atan2(_nb[1], _nb[0]), math.atan2(-_nb[1], -_nb[0])]
_cands.sort(key=lambda c_: abs((c_ - _psi_now + math.pi) % (2 * math.pi) - math.pi))
_aw = np.array([0.0, 0.0, -1.0])
_cw = np.array([math.cos(_cands[0]), math.sin(_cands[0]), 0.0])
_Rw = np.column_stack([_aw, _cw, np.cross(_aw, _cw)]) @ _B.T
_top = float(box_aabb[1][2])
_cxy = 0.5 * (np.array(box_aabb[0][:2]) + np.array(box_aabb[1][:2]))
_tcp_pos = np.array([_cxy[0], _cxy[1], _top - 0.05]) - _Rw @ _mid_tcp
held['toolbox_tcp_above_base'] = float(_tcp_pos[2] - box_aabb[0][2])
held['toolbox_tray_pose'] = (q_rot(qr, _tcp_pos - bp), q_mul(qr, _rotm_to_quat(_Rw)))
_mc = _mesh_center_and_z_bounds_world(ITEM_PRIM)
held['toolbox_settled_center'] = q_rot(qr, np.array(_mc[0]) - bp)
log(f'파지 자세: 닫힘축 방위 {math.degrees(_cands[0]):.0f}° (상자 긴 변 {math.degrees(math.atan2(_u[1], _u[0])):.0f}°) · TCP {np.round(_tcp_pos, 3).tolist()} · TCP 높이(상자 바닥 위) {held["toolbox_tcp_above_base"]:.3f} m')

INIT_OBST = {o['name']: _live_world_aabb(o['prim']) for o in OBST}

task = ArmTask('tp-1', 'place', 'tray', motion, rcfg, cfg, held)      # 베이스 이동은 ArmTask 내장 바퀴 구동(cmd_vel 처럼 단순 주행)
if args.skip_drift_guard:       # 시험 한정: 정차 위치를 옮기면 시뮬 로봇이 팔 반작용으로 1~2 cm 밀려 기존 '트레이 드리프트' 가드(1.5 cm)가 걸린다
    task._toolbox_tray_checked = True
names = [n for n, _ in task.steps]
log(f'계획 단계: {names}')
if not args.place:
    cut = names.index('tray_scan') + 1 if 'tray_scan' in names else len(names)
    task.steps = task.steps[:cut]


def overlap(a_lo, a_hi, b_lo, b_hi, gap=0.0):
    return (a_lo[0] < b_hi[0] + gap and a_hi[0] > b_lo[0] - gap and a_lo[1] < b_hi[1] + gap and a_hi[1] > b_lo[1] - gap)


def draw_marker(slot, height_m):
    prim = '/World/items/planned_slot'
    cube = UsdGeom.Cube.Define(stage, prim)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(slot.x_m, slot.y_m, TABLE_Z + 0.004))
    xf.AddScaleOp().Set(Gf.Vec3f(slot.size_x_m, slot.size_y_m, 0.008))
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.9, 0.2)])
    cube.CreateDisplayOpacityAttr([0.55])


BASE0 = np.array(base[0][:2])
result = {'scenario': args.scenario, 'item': args.item, 'obstacles': [], 'verdict': 'FAIL', 'reason': ''}
t_wall_end = None
_last = [None]


def trace(name):
    tcp = world_pose(rcfg['tcp_prim'])
    mc = _mesh_center_and_z_bounds_world(ITEM_PRIM)
    obs = ' '.join(f'{o["name"]}=({b[0][0]:.2f},{b[0][1]:.2f},{b[0][2]:.2f})' for o in OBST for b in [_live_world_aabb(o['prim'])] if b is not None)
    log(f'  [{sim_t[0]:6.1f}s] 단계 {name}: TCP {np.round(tcp[0], 3).tolist()} · 상자중심 {np.round(mc[0], 3).tolist()} · 장애물lo {obs}')


while app.is_running() and not task.done and sim_t[0] < args.timeout:
    _nm = task.steps[task.i][0]
    if _nm != _last[0]:
        _last[0] = _nm
        trace(_nm)
    task.step(sim_t[0])
    step(render=(not task.done and task.steps[task.i][0] == 'tray_scan'))
log(f'task done={task.done} ok={task.ok} reason={task.reason!r} (sim {sim_t[0]:.1f}s)')

slot = getattr(task, '_scan_slot', None)
obst_boxes = []
for o in OBST:
    b = _live_world_aabb(o['prim'])
    if b is not None:
        obst_boxes.append((o['name'], b))
        result['obstacles'].append({'name': o['name'], 'lo': np.round(b[0], 3).tolist(), 'hi': np.round(b[1], 3).tolist()})
if slot is None:
    result['reason'] = task.reason or 'no_slot'
else:
    s_lo = np.array([slot.x_m - slot.size_x_m / 2, slot.y_m - slot.size_y_m / 2])
    s_hi = np.array([slot.x_m + slot.size_x_m / 2, slot.y_m + slot.size_y_m / 2])
    clash = [n for n, b in obst_boxes if overlap(s_lo, s_hi, b[0][:2], b[1][:2])]
    tb = _live_world_aabb(TRAY_TOP)
    in_tray = bool(tb is not None and s_lo[0] >= tb[0][0] and s_hi[0] <= tb[1][0] and s_lo[1] >= tb[0][1] and s_hi[1] <= tb[1][1])
    _fp = np.array([0.324, 0.137]) / 2
    result['default_spot_blocked'] = [n for n, b in obst_boxes if overlap(nominal - _fp, nominal + _fp, b[0][:2], b[1][:2])]
    result['planned_slot'] = {'x': slot.x_m, 'y': slot.y_m, 'size': [slot.size_x_m, slot.size_y_m]}
    result['planned_overlaps'] = clash
    result['planned_in_tray'] = in_tray
    result['approach_m'] = round(float(getattr(task, '_scan_approach_m', 0.0)), 3)
    _bn = np.array(world_pose(robot_base_path(rcfg))[0][:2])
    result['base_return_err_m'] = round(float(np.linalg.norm(_bn - BASE0)), 3)
    draw_marker(slot, height)
    ok = not clash and in_tray and (result['approach_m'] < 1e-3 or not args.place or result['base_return_err_m'] < 0.05) and (args.scenario == 'empty' or bool(result['default_spot_blocked']))   # 기본 자리가 막히지 않은 시나리오는 시험이 되지 않는다
    if args.place:
        fin = _live_world_aabb(ITEM_PRIM)
        f_lo, f_hi = fin[0][:2], fin[1][:2]
        f_clash = [n for n, b in obst_boxes if overlap(f_lo, f_hi, b[0][:2], b[1][:2])]
        on_tray = bool(abs(float(fin[0][2]) - TABLE_Z) < 0.04 and tb is not None and f_lo[0] >= tb[0][0] - 0.02 and f_hi[0] <= tb[1][0] + 0.02
                       and f_lo[1] >= tb[0][1] - 0.02 and f_hi[1] <= tb[1][1] + 0.02)
        result['final_item'] = {'lo': np.round(fin[0], 3).tolist(), 'hi': np.round(fin[1], 3).tolist()}
        result['final_overlaps'] = f_clash
        result['final_on_tray'] = on_tray
        moved = {n: round(float(np.linalg.norm((b[0] - INIT_OBST[n][0])[:2])), 3) for n, b in obst_boxes if INIT_OBST.get(n) is not None}
        disturbed = [n for n, d in moved.items() if d > 0.02]
        result['obstacle_shift_m'] = moved
        result['disturbed'] = disturbed
        ok = ok and task.ok and not f_clash and on_tray and not disturbed
    result['verdict'] = 'PASS' if ok else 'FAIL'
    result['reason'] = task.reason
(OUT / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
log(f'RESULT: {result["verdict"]} scenario={args.scenario} reason={result["reason"]!r} slot={result.get("planned_slot")} '
    f'overlaps={result.get("planned_overlaps")} in_tray={result.get("planned_in_tray")}')
if args.gui and args.hold > 0:
    import time
    t_end = time.time() + args.hold
    while app.is_running() and time.time() < t_end:
        world.render()
        time.sleep(0.03)
app.close()
