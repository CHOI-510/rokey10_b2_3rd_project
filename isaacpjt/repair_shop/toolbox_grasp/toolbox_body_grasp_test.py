#!/usr/bin/env python3
"""공구상자 몸통 수직 파지 → 로봇 트레이 홈 넣기 시험 (Isaac Sim 5.1 · ROS 없음 · robot1 단독 standalone).

대상 에셋: PR #65 의 Toolbox_A/B_Gripper.usda (폭 110 mm · 손잡이 없음). 관제가 주는 것은 '보관 위치' xy 뿐.
흐름 (GT 좌표는 판정·기록에만 쓰고 계획에는 쓰지 않는다)
  1) 로봇을 보관 위치 앞(standoff 0.80 m)에 세운다.
  2) CV: 손목 D455 깊이로 내려다봄 → 테이블 평면 위 점군 → 상자 윗면(최상단 6 mm 층) → PCA 로 중심 · 긴 축.
  3) 파지: 팔꿈치가 위로 가는 IK 해(관절 직행)로 상자 위에 이동 → 수직으로 내려 닫힘축을 긴 축에 수직으로 두고
     윗면 아래 50 mm 에서 양쪽 긴 옆면을 조임 → 들기.
  4) 운반: UR 베이스 축 공전 + 손목 yaw 동시 보간 → 홈 위 → 수직으로 내림 (홈 실시간 위치로 xy 보정) → 열기 → 위로 후퇴.

판정 (모두 만족해야 PASS)
  lift: 들기 후 상자 상승 ≥ 0.05 m · placed: 상자 중심이 홈 중심 xy 3 cm 이내 · 기울기 ≤ 5° · 바닥이 홈 바닥 ±1.5 cm
  released: 후퇴 후 그리퍼와 떨어져 있음
※ 옛 손잡이 걸기·손잡이 패드·쐐기·거치대 등 옵션은 손잡이 형상 USD 전용 진단 코드로 남겨 둠 (현재 USD 에서는 사용 불가).

실행: toolbox_grasp/run.sh --out DIR [--item toolbox_A|toolbox_B] [--occupied toolbox_B] [--xy-noise 0.03 -0.02 --yaw-noise-deg 10] [--record 0.1]
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--item', default='toolbox_A', choices=['toolbox_A', 'toolbox_B'])
ap.add_argument('--slot', default=None, help='넣을 홈 이름 (기본 = item 과 같은 이름)')
ap.add_argument('--gui', action='store_true')
ap.add_argument('--standoff', type=float, default=None, help='로봇 차체 중심 ↔ 상자 중심 앞뒤 거리 (m). 기본: 걸기 0.95 · 위에서 집기 0.80 (더 가까이 서서 팔꿈치가 위로 접히게)')
ap.add_argument('--lateral', type=float, default=0.0, help='상자가 로봇 기준 왼쪽(+)으로 치우친 양 (m)')
ap.add_argument('--hook-frac', type=float, default=0.40, help='구멍 높이 비율 (0=몸통 윗면, 1=바 윗면)')
ap.add_argument('--insert', type=float, default=0.035, help='패드 중심이 바 중심을 지나 더 들어갈 거리 (m)')
ap.add_argument('--tilt-deg', type=float, default=8.0, help='손끝을 위로 드는 각 (상자가 손끝으로 미끄러지지 않게)')
ap.add_argument('--carry-speed', type=float, default=1.2, help='공전(J1) 구간 관절 최대 속도 rad/s (min-jerk 한 번에 재생)')
ap.add_argument('--carry-blend-m', type=float, default=0.06, help='운반 경유점이 이 거리 안이면 멈추지 않고 다음 점으로 (m)')
ap.add_argument('--lift', type=float, default=0.12, help='걸고 들어올리는 높이 (m)')
ap.add_argument('--carry-z', type=float, default=0.40, help='운반 고도: 페데스탈 윗면 위 상자 바닥 높이 (m)')
ap.add_argument('--yaw-noise-deg', type=float, default=0.0, help='상자 배치 yaw 교란 (일반화 시험)')
ap.add_argument('--xy-noise', type=float, nargs=2, default=[0.0, 0.0], help='상자 배치 xy 교란 (m)')
ap.add_argument('--clamp', action=argparse.BooleanOptionalAction, default=True,
                help='구멍에 아래 손가락을 넣은 뒤 그리퍼를 닫아 위 손가락으로 바를 눌러 고정 (--no-clamp = 순수 걸기)')
ap.add_argument('--bar-thick', type=float, default=0.025, help='바 두께 추정 (위에서는 안 보임 · 클램프 시 상자 상승량 계산)')
ap.add_argument('--slot-clear', type=float, default=None,
                help='세션 한정: 공구상자 홈 y(좌우) 한쪽 여유(m)로 홈을 다시 만듦 (기본 = 커밋된 USD · 여유 5 mm)')
ap.add_argument('--unhook-drop', type=float, default=0.025, help='그리퍼를 연 뒤 후퇴 전에 더 내리는 높이 (손끝 갈고리가 바를 지나도록, m)')
ap.add_argument('--occupied', default=None, choices=['toolbox_A', 'toolbox_B'],
                help='이 홈에 상자를 미리 넣어 둠 → 그리퍼 몸통이 반대편에 오도록 접근 (관제가 주는 트레이 상태 대역)')
ap.add_argument('--flip-place', action='store_true', help='진단: 홈 접근 방향을 기본의 반대로 (이웃 상자 없이 방향 효과만 분리)')
ap.add_argument('--occ-bias', type=float, default=0.005, help='이웃 홈이 차 있으면 놓기 목표를 이웃 반대쪽으로 치우치는 양 (m)')
ap.add_argument('--search-mm', type=float, default=6.0, help='넣기 막힘 시 재시도 탐색 간격 (mm, 0 = 탐색 안 함)')
ap.add_argument('--handle-pad', action='store_true', help='손잡이 전용 패드(바가 끼는 홈 리브 2개) 부착')
ap.add_argument('--pad-rib-h', type=float, default=0.010)
ap.add_argument('--pad-rib-t', type=float, default=0.006)
ap.add_argument('--pad-gap', type=float, default=0.034, help='홈 폭 (바 접근방향 두께 30 mm + 여유)')
ap.add_argument('--pad-tip-off', type=float, default=0.0, help='홈의 손끝쪽 벽이 패드 손끝에서 안쪽으로 떨어진 거리')
ap.add_argument('--pad-widen', type=float, default=0.0)
ap.add_argument('--wedge', action='store_true',
                help='손잡이 구멍 윗부분을 사다리꼴(아래 넓고 위 좁음)로 좁히는 쐐기 2개를 상자에 붙임 (세션 레이어 · 원본 USD 불변)')
ap.add_argument('--wedge-top', type=float, default=0.045, help='사다리꼴 윗변 폭 (m) = 손가락이 앉는 자리')
ap.add_argument('--wedge-depth', type=float, default=0.015, help='쐐기 y(바 두께 방향) 반폭 (m)')
ap.add_argument('--topdown', action='store_true',
                help='위에서 집기: 그리퍼를 수직으로 내려 두 패드가 바의 앞·뒷면을 양쪽에서 조임 (구멍에 손가락을 넣지 않음)')
ap.add_argument('--elbow-up', action=argparse.BooleanOptionalAction, default=True,
                help='위에서 집기: 팔꿈치가 위로 가는 IK 해를 먼저 찾아 그 관절로 이동 (상자·책상 쪽으로 팔꿈치가 처지는 해 방지)')
ap.add_argument('--td-up', type=float, default=0.005, help='위에서 집기: 닫힌 패드 중심이 바 중심보다 높은 양 (m)')
ap.add_argument('--td-dz', type=float, default=0.023, help='위에서 집기: 닫히는 동안 패드가 손끝 방향(아래)으로 미끄러지는 양 (측정값 m)')
ap.add_argument('--record', type=float, default=0.0,
                help='GIF 용 프레임 저장 간격 (시뮬 s, 0 = 끔). OUT/frames/*.png 로 저장 (Git 제외 대상)')
ap.add_argument('--ccd', action=argparse.BooleanOptionalAction, default=False,
                help='상자 몸체 CCD + 그리퍼 링크 speculative CCD 켬 (perception/physics_collision.py 와 같은 설정) — 패드가 얇은 바를 건너뛰는 터널링 확인용')
ap.add_argument('--td-squeeze', type=float, default=0.0,
                help='위에서 집기: 닫은 뒤 손가락 목표각을 빈 손 닫힘 상한(≈36.9°)보다 이만큼(deg) 더 닫는 쪽으로 올려 조임 힘을 유지 (0 = 기존)')
ap.add_argument('--contact-log', action='store_true', help='진단: PhysX 접촉 보고로 그리퍼-상자 접촉력(N)을 닫는/들어올리는 동안 기록')
ap.add_argument('--bar-flat', type=float, default=0.0,
                help='진단(세션 레이어): 손잡이 바를 모서리 깎임 없는 직육면체로 교체 — 높이 H(m), 두께 0.030. 0 = 원본 형상 (이 값을 쓰면 --bar-thick 도 H 로 맞출 것)')
ap.add_argument('--carry-scale', type=float, default=1.0, help='운반(상자를 든 상태) 속도 배율 (가속도 영향 확인용)')
ap.add_argument('--body-grasp', action=argparse.BooleanOptionalAction, default=True,
                help='위에서 집기(--topdown 포함)로 손잡이 대신 상자 몸통 윗부분의 긴 옆면 두 곳을 조임. 시뮬 한정으로 상자 폭을 줄이고 손잡이를 끔')
ap.add_argument('--trace-slot', action='store_true', help='홈 위·삽입 중 상자-홈 상대 위치/기울기/접촉력을 0.05 s 마다 기록 (진단)')
ap.add_argument('--no-slot-track', action='store_true', help='홈 실시간 위치 보정을 끔 (A/B 비교용)')
ap.add_argument('--body-native', action=argparse.BooleanOptionalAction, default=True,
                help='--body-grasp: 커밋된 USD 가 이미 폭 축소·손잡이 제거본(PR #65) → 세션 변환 없음. --no-body-native = 옛 손잡이 USD 를 세션 레이어에서 변환(진단)')
ap.add_argument('--body-width', type=float, default=0.110, help='--body-grasp: 시뮬 한정 상자 폭 (m, 원본 0.145)')
ap.add_argument('--body-grip-depth', type=float, default=0.05, help='--body-grasp: 닫힌 패드 중심이 상자 윗면보다 낮은 양 (m)')
ap.add_argument('--holder', action='store_true',
                help='진단: 상자 둘레에 낮은 턱(거치대 · 정적 충돌체)을 세워 옆으로 밀려도 넘어지지 않게 함 (세션 레이어)')
ap.add_argument('--holder-h', type=float, default=0.04, help='거치대 턱 높이 (m)')
ap.add_argument('--holder-clear', type=float, default=0.008, help='상자와 턱 사이 한쪽 여유 (m)')
ap.add_argument('--record-close', action='store_true', help='--record 카메라를 집는 순간 바 근처 확대 시점으로 옮김 (진단)')
ap.add_argument('--probe-pad', action='store_true', help='클램프 후 바 위치를 패드 좌표로 기록')
ap.add_argument('--res', type=int, nargs=2, default=[640, 480])
ap.add_argument('--timeout', type=float, default=240.0, help='전체 시뮬 시간 상한 (s)')
args, kit_args = ap.parse_known_args()
if args.body_grasp:
    args.topdown = True
if args.standoff is None:
    args.standoff = 0.80 if args.topdown else 0.95
kit_args.append('--/app/useFabricSceneDelegate=false')

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': not args.gui, 'extra_args': kit_args})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

from spawn import load_config, spawn_world  # noqa: E402
from shop_config import asset_path  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
LOG = open(OUT / 'hook_log.txt', 'w', encoding='utf-8')


def log(msg):
    line = f'[toolbox_hook] {msg}'
    print(line, flush=True)
    LOG.write(line + '\n')
    LOG.flush()


# ── 장면: robot1 만 · 보관 위치 앞에 정차 ────────────────────────────────
cfg = load_config()
cfg['grasp_mode'] = 'physics'
# main(#52 병합 후)은 공구상자를 toolbox_table_items 에 두고 tool_table_set 으로 고른다. 이전 구조(tool_table_items)도 지원.
ITEMS_KEY = 'tool_table_items'
item_cfg = None
for v in cfg.values():
    if isinstance(v, dict) and 'toolbox_table_items' in v and args.item in v['toolbox_table_items']:
        ITEMS_KEY = 'toolbox_table_items'
        v['tool_table_set'] = 'toolbox'
    if isinstance(v, dict) and ITEMS_KEY in v and args.item in v[ITEMS_KEY]:
        item_cfg = v[ITEMS_KEY][args.item]
        break
if item_cfg is None:
    raise SystemExit(f'sim_config 에서 {args.item} 항목을 찾지 못함')
store_xy = np.array(item_cfg['xy'], float)                      # 관제가 주는 '보관 위치'
log(f'관제 보관 위치 {args.item}: xy={store_xy.tolist()}')
# 교란은 실제 물체만 옮긴다 (CV 가 찾아야 함 · 로봇 정차 위치는 보관 위치 기준 그대로)
for v in cfg.values():
    if isinstance(v, dict) and ITEMS_KEY in v:
        ti = v[ITEMS_KEY][args.item]
        ti['xy'] = [float(store_xy[0] + args.xy_noise[0]), float(store_xy[1] + args.xy_noise[1])]
        ti['yaw_deg'] = float(ti.get('yaw_deg', 0.0)) + args.yaw_noise_deg
# 테이블은 상자보다 -y 쪽 · 로봇은 +y 쪽에서 -y 를 바라봄
yaw_r = -math.pi / 2
fwd = np.array([math.cos(yaw_r), math.sin(yaw_r)])
left = np.array([-fwd[1], fwd[0]])
base_xy = store_xy - fwd * args.standoff - left * args.lateral
r1 = next(r for r in cfg['robots'] if r['name'] == 'robot1')
orig_spawn = list(r1['spawn'])                                # 장면 USD 안 robot1 위치 (clone_spawn 기준)
new_spawn = [float(base_xy[0]), float(base_xy[1]), yaw_r]
cfg['robots'] = [r1]
cfg['spawn_from_config'] = True
cfg['build_graphs'] = False
for _v in cfg.values():                                          # main 기본은 pedestal: column — 트레이 홈이 있는 tray 로 강제
    if isinstance(_v, dict) and isinstance(_v.get('robot_hardware'), dict):
        _v['robot_hardware']['pedestal'] = 'tray'

if args.slot_clear is not None:
    import robot_hardware as rh
    rh.PEDESTAL_USD_DIR = Path('/nonexistent_pedestal_override')     # 코드 생성 경로 사용 (USD 와 동일 형상 · #52 검증)
    BOX_L, BOX_W = 0.32, 0.145
    for k in ('toolbox_A', 'toolbox_B'):
        x0, x1, y0, y1, d = rh.TRAY_LAYOUTS['gripper'][k]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        hy = BOX_W / 2 + args.slot_clear                             # y(손가락 축)만 넓힘 · x 는 블록 윤곽 때문에 그대로
        rh.TRAY_LAYOUTS['gripper'][k] = (x0, x1, cy - hy, cy + hy, d)
    log(f'세션 홈 재생성: 한쪽 여유 {args.slot_clear * 1000:.0f} mm · {rh.TRAY_LAYOUTS["gripper"]}')
world = spawn_world(cfg)
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402

stage = get_current_stage()
rcfg = cfg['robots'][0]
from clone_spawn import _spawn_matrix  # noqa: E402
_rp = stage.GetPrimAtPath(rcfg['prim'])
_local = UsdGeom.Xformable(_rp).GetLocalTransformation()
UsdGeom.Xformable(_rp).MakeMatrixXform().Set(_local * _spawn_matrix(orig_spawn).GetInverse() * _spawn_matrix(new_spawn))
rcfg['spawn'] = new_spawn
from arm_link import (q_inv, q_mul, q_rot, world_pose, _quat_to_rotm, _rotm_to_quat,  # noqa: E402
                      resolve_rigid_body_path)
from arm_motion import SmoothArmMotion  # noqa: E402

slots = rcfg.get('base_tray_slots') or {}
slot_name = args.slot or args.item
if slot_name not in slots:
    log(f'ERROR 홈 {slot_name} 없음 (slots={list(slots)}) · PR #52 pedestal: tray 필요')
    app.close()
    sys.exit(2)
item_prim = item_cfg['prim']
log(f'robot1 spawn={np.round(base_xy, 3).tolist()} yaw={math.degrees(yaw_r):.0f}° · slot={slots[slot_name]}')

# ── 손잡이 전용 패드 (세션 레이어 · 원본 USD 불변) ─────────────────────────
RP = rcfg['prim']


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


def add_handle_pad(rib_h, rib_t, gap, tip_from_tip, widen):
    """각 패드 안쪽 면에 바가 끼는 홈(리브 2개: 손끝 쪽 · 손바닥 쪽)을 만든다.
    홈 폭 = gap (바 접근 방향 두께 + 여유) · 홈의 손끝 쪽 벽은 패드 손끝에서 tip_from_tip 안쪽.
    widen: 바 길이 방향(u_w)으로 패드를 넓힌 양 (m, 양쪽 합)."""
    info = {}
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for side in ('left', 'right'):
            g = pad_geometry(side)
            pad = g['pad']
            col_parent = f'{pad.GetPath()}/collisions'
            cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            inv = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(col_parent)).GetInverse()
            R0 = _quat_to_rotm(world_pose(str(pad.GetPath()))[1])
            c0 = np.array(world_pose(str(pad.GetPath()))[0]) + R0 @ g['c_loc']
            u_in, u_tip, u_w = R0 @ g['u_in'], R0 @ g['u_tip'], R0 @ g['u_w']
            face = c0 + u_in * (0.5 * g['L_in'] + 0.005)          # 고무 캡 5 mm 바깥
            tip = face + u_tip * (0.5 * g['L_tip'])
            Lw = g['L_w'] + widen
            parts = {
                'rib_tip': tip - u_tip * (tip_from_tip + 0.5 * rib_t),
                'rib_base': tip - u_tip * (tip_from_tip + rib_t + gap + 0.5 * rib_t),
            }
            for nm, ctr in parts.items():
                ctr = ctr + u_in * (0.5 * rib_h)
                W = Gf.Matrix4d(1.0)
                rows = [u_in * rib_h, u_tip * rib_t, u_w * Lw]
                for r in range(3):
                    W.SetRow(r, Gf.Vec4d(*[float(x) for x in rows[r]], 0.0))
                W.SetRow(3, Gf.Vec4d(*[float(x) for x in ctr], 1.0))
                path = f'{col_parent}/handle_pad_{nm}'
                cube = UsdGeom.Cube.Define(stage, path)
                cube.CreateSizeAttr(1.0)
                xf = UsdGeom.Xformable(cube)
                xf.ClearXformOpOrder()
                xf.AddTransformOp().Set(W * inv)
                UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
                mat = UsdShade.Material(stage.GetPrimAtPath('/World/Looks/rubber_pad')) if False else None
                vis = UsdGeom.Cube.Define(stage, f'{pad.GetPath()}/handle_pad_{nm}_visual')
                vis.CreateSizeAttr(1.0)
                xv = UsdGeom.Xformable(vis)
                xv.ClearXformOpOrder()
                invp = cache.GetLocalToWorldTransform(pad).GetInverse()
                xv.AddTransformOp().Set(W * invp)
                vis.CreateDisplayColorAttr().Set([Gf.Vec3f(0.9, 0.35, 0.1)])
            info[side] = {k: round(v, 4) for k, v in g.items() if k.startswith('L_')}
    return info


def add_handle_wedge(top_w, half_y):
    """창(구멍: x ±0.075, z 0.25~0.33) 위쪽 두 모서리를 삼각기둥으로 채워 사다리꼴(윗변 top_w)로 만든다.
    상자(rigid body) 자식으로 붙인다 → 상자와 함께 움직인다."""
    bar = next(pp for pp in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()) if pp.GetName() == 'GripBar')
    parent = str(bar.GetPath().GetParentPath())
    ext = UsdGeom.Mesh(bar).GetExtentAttr().Get()
    z_top = float(ext[0][2])                                      # 바 아래면 = 창 천장
    xw = 0.075
    z_bot = 0.25
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for nm, sx in (('wedge_L', -1.0), ('wedge_R', 1.0)):
            tri = [(sx * xw, z_bot), (sx * xw, z_top), (sx * 0.5 * top_w, z_top)]
            pts = [Gf.Vec3f(x, y, z) for (x, z) in tri for y in (-half_y, half_y)]
            mesh = UsdGeom.Mesh.Define(stage, f'{parent}/{nm}')
            mesh.CreatePointsAttr(pts)
            mesh.CreateFaceVertexCountsAttr([3, 3, 4, 4, 4])
            # 점 순서: (tri0,-y)(tri0,+y)(tri1,-y)(tri1,+y)(tri2,-y)(tri2,+y)
            mesh.CreateFaceVertexIndicesAttr([0, 2, 4, 1, 5, 3, 0, 1, 3, 2, 2, 3, 5, 4, 4, 5, 1, 0])
            mesh.CreateSubdivisionSchemeAttr('none')
            mesh.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.35, 0.1)])
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('convexHull')
    return {'parent': parent, 'z_ceiling': round(z_top, 4), 'top_w': top_w, 'depth': 2 * half_y}


occptr = None
occ_prim = None
if args.occupied:
    from pxr import UsdPhysics  # noqa: F401
    m_s = UsdGeom.Xformable(stage.GetPrimAtPath(slots[args.occupied])).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    fx_s = m_s.TransformDir(Gf.Vec3d(1, 0, 0))
    occ_prim = f'/World/items/tray_{args.occupied}'
    pr_ = UsdGeom.Xform.Define(stage, occ_prim).GetPrim()
    pr_.GetReferences().AddReference(str(asset_path(f'toolbox_{args.occupied[-1]}')))
    xf_ = UsdGeom.Xformable(pr_)
    t_ = m_s.ExtractTranslation()
    xf_.AddTranslateOp().Set(Gf.Vec3d(t_[0], t_[1], t_[2] + 0.01))
    xf_.AddRotateZOp().Set(math.degrees(math.atan2(fx_s[1], fx_s[0])))
    log(f'이웃 홈 {args.occupied} 에 상자 미리 배치')
if args.body_grasp and not args.body_native:
    _f = args.body_width / 0.145
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for _pr in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()):
            if not _pr.IsA(UsdGeom.Mesh):
                continue
            if _pr.GetName() in ('GripBar', 'HandlePost_0', 'HandlePost_2'):
                if _pr.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(_pr).GetCollisionEnabledAttr().Set(False)
                UsdGeom.Imageable(_pr).MakeInvisible()
                continue
            _m = UsdGeom.Mesh(_pr)
            _pts = _m.GetPointsAttr().Get()
            if _pts is None:
                continue
            _new = [Gf.Vec3f(float(q[0]), float(q[1]) * _f, float(q[2])) for q in _pts]
            _m.GetPointsAttr().Set(_new)
            _m.GetExtentAttr().Set(UsdGeom.Boundable.ComputeExtentFromPlugins(_m, Usd.TimeCode.Default()) or [Gf.Vec3f(min(q[i] for q in _new) for i in range(3)), Gf.Vec3f(max(q[i] for q in _new) for i in range(3))])
    log(f'몸통 잡기 시험: 상자 폭 {0.145 * 1000:.0f} → {args.body_width * 1000:.0f} mm (y 축소 ×{_f:.3f}) · 손잡이 충돌·형상 끔 (세션 레이어, 원본 USD 불변)')
if args.bar_flat > 0:
    _bar = next(pp for pp in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()) if pp.GetName() == 'GripBar')
    _H, _x, _y, _z0 = args.bar_flat, 0.11, 0.015, 0.33
    _pts = [(sx * _x, sy * _y, z) for sx in (-1, 1) for sy in (-1, 1) for z in (_z0, _z0 + _H)]
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        _m = UsdGeom.Mesh(stage.GetPrimAtPath(_bar.GetPath()))
        _m.GetPointsAttr().Set([Gf.Vec3f(*q) for q in _pts])
        _m.GetFaceVertexCountsAttr().Set([4] * 6)
        _m.GetFaceVertexIndicesAttr().Set([0, 1, 3, 2, 4, 6, 7, 5, 0, 4, 5, 1, 2, 3, 7, 6, 0, 2, 6, 4, 1, 5, 7, 3])
        _m.GetExtentAttr().Set([Gf.Vec3f(-_x, -_y, _z0), Gf.Vec3f(_x, _y, _z0 + _H)])
        for _a in ('normals', 'primvars:normals'):
            if _m.GetPrim().HasAttribute(_a):
                _m.GetPrim().GetAttribute(_a).Block()
    log(f'바 형상 교체(세션 레이어): 직육면체 220×30×{_H * 1000:.0f} mm · z {_z0:.2f}~{_z0 + _H:.3f}')
if args.wedge:
    log(f'손잡이 쐐기 부착: {add_handle_wedge(args.wedge_top, args.wedge_depth)}')
if args.handle_pad:
    hp = add_handle_pad(args.pad_rib_h, args.pad_rib_t, args.pad_gap, args.pad_tip_off, args.pad_widen)
    log(f'손잡이 패드 부착: {hp}')
CF = {'f': {}}
if args.contact_log:
    from math import sqrt as _sqrt

    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, PhysxSchema
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(resolve_rigid_body_path(item_prim))).CreateThresholdAttr().Set(0.0)
        for _b in Usd.PrimRange(stage.GetPrimAtPath(RP)):
            if _b.HasAPI(UsdPhysics.RigidBodyAPI) and _b.GetName().startswith('gripper_'):
                PhysxSchema.PhysxContactReportAPI.Apply(_b).CreateThresholdAttr().Set(0.0)

    def _on_contact(headers, data):
        try:
            for h in headers:
                a = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
                b = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
                it = a if item_prim in a else (b if item_prim in b else None)
                if it is None:
                    continue
                other = b if it == a else a
                if not h.num_contact_data:
                    continue
                if '/gripper_' not in other:                       # 그리퍼 외 접촉(홈 벽·바닥 등)도 이름별로 기록 (홈 삽입 진단)
                    cs = data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                    imp = sum(_sqrt(sum(float(v) ** 2 for v in c.impulse)) for c in cs)
                    key = 'env:' + other.split('/')[-1] + '<-' + it.split('/')[-1]
                    CF['f'][key] = CF['f'].get(key, 0.0) + imp * 240.0
                    if imp > 0.0:                                   # 접촉점(월드) 평균 → 로그에서 홈 로컬로 변환
                        CF.setdefault('pt', {})[key] = np.mean([[float(v) for v in c.position] for c in cs], axis=0)
                    continue
                cs = data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                imp = sum(_sqrt(sum(float(v) ** 2 for v in c.impulse)) for c in cs)
                nm = ('L' if 'left' in other else 'R' if 'right' in other else other.split('/')[-1]) + ('pad' if 'finger_pad' in other else '')
                key = f'{nm}:{it.split("/")[-1]}'
                CF['f'][key] = CF['f'].get(key, 0.0) + imp * 240.0
        except Exception:  # noqa: BLE001
            pass

    CF['sub'] = get_physx_simulation_interface().subscribe_contact_report_events(_on_contact)
if args.ccd:
    from pxr import PhysxSchema
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        _rbp = stage.GetPrimAtPath(resolve_rigid_body_path(item_prim))
        PhysxSchema.PhysxRigidBodyAPI.Apply(_rbp).CreateEnableCCDAttr().Set(True)
        _n = 0
        for _b in Usd.PrimRange(stage.GetPrimAtPath(RP)):
            if _b.HasAPI(UsdPhysics.RigidBodyAPI) and _b.GetName().startswith(('ur_', 'gripper_', 'd455_')):
                PhysxSchema.PhysxRigidBodyAPI.Apply(_b).CreateEnableSpeculativeCCDAttr().Set(True)
                _n += 1
    log(f'CCD 켬: 상자 몸체 + 로봇 링크 {_n}개 speculative')
motion = SmoothArmMotion(world, rcfg, cfg)
motion.attach_physics(world)
if args.carry_scale != 1.0:
    for _a in ('carry_cart_speed', 'carry_joint_speed'):
        if hasattr(motion, _a):
            setattr(motion, _a, float(getattr(motion, _a)) * args.carry_scale)
    log(f'운반 속도 배율 {args.carry_scale}: cart {getattr(motion, "carry_cart_speed", None)} · joint {getattr(motion, "carry_joint_speed", None)}')
world.reset()

rb_item = resolve_rigid_body_path(item_prim)
PHYS_DT = 1.0 / 240.0
sim_t = [0.0]


REC = {'on': False, 'next': 0.0, 'n': 0}


def rec_init(target, eye, size=(720, 450)):
    """GIF 용 카메라 (장면 전체가 보이는 고정 시점) 를 만든다."""
    from isaacsim.core.utils.viewports import set_camera_view
    cam_p = '/World/hook_cam_rec'
    c = UsdGeom.Camera.Define(stage, cam_p)
    c.CreateFocalLengthAttr(18.0)
    REC['rp'] = rep.create.render_product(cam_p, size)
    set_camera_view(eye=list(map(float, eye)), target=list(map(float, target)), camera_prim_path=cam_p)
    REC['an'] = rep.AnnotatorRegistry.get_annotator('rgb')
    REC['an'].attach([REC['rp']])
    (OUT / 'frames').mkdir(exist_ok=True)
    REC['on'] = True
    REC['next'] = sim_t[0]


def rec_grab():
    img = np.asarray(REC['an'].get_data())
    if img.size:
        Image.fromarray(img[..., :3].astype(np.uint8)).save(OUT / 'frames' / f'f{REC["n"]:05d}.png')
        REC['n'] += 1


_GUI_N = [0]


def step(n=1, render=None):
    for _ in range(n):
        want = REC['on'] and sim_t[0] >= REC['next']
        if args.contact_log:
            CF['f'] = {}
        if args.gui and render is None:      # GUI: 물리는 render=False, 화면은 8스텝(≈30Hz)마다 따로 갱신
            world.step(render=False)
            _GUI_N[0] += 1
            if _GUI_N[0] % 8 == 0:
                world.render()
        else:
            world.step(render=bool(args.gui) if render is None else render)
        sim_t[0] += world.get_physics_dt() if hasattr(world, 'get_physics_dt') else PHYS_DT
        if want:
            world.render()          # 렌더 전용 갱신 (물리 스텝을 추가로 돌리지 않게 step(render=True) 대신 사용)
            rec_grab()
            REC['next'] += args.record


def run(name, fn, timeout=30.0):
    t0 = sim_t[0]
    while sim_t[0] - t0 < timeout and sim_t[0] < args.timeout:
        r = fn()
        if r == 'done':
            log(f'  {name}: done ({sim_t[0] - t0:.2f}s)')
            return True
        if r == 'fail':
            log(f'  {name}: FAIL (IK/limit)')
            return False
        step()
    log(f'  {name}: TIMEOUT')
    return False


def item_state():
    p, q = world_pose(rb_item)
    R = _quat_to_rotm(q)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return np.array(p, float), np.array(q, float), tilt


step(120, render=False)                                    # 안착
if args.gui:                                                # 내 시점: 로봇·상자가 한눈에 보이는 위치에서 시작
    from isaacsim.core.utils.viewports import set_camera_view as _scv
    _t = [float(base_xy[0]), float(base_xy[1]) - 0.4, 0.8]
    _scv(eye=[_t[0] + 2.6, _t[1] - 1.4, 1.9], target=_t)
p0_item, q0_item, _ = item_state()
log(f'GT(판정용) 상자 초기 위치 {np.round(p0_item, 3).tolist()}')
if args.holder:
    _pp, _qq = world_pose(rb_item)
    _R = _quat_to_rotm(_qq)
    _fx, _fy = _R[:, 0], _R[:, 1]
    _hx, _hy, _t = 0.16 + args.holder_clear, 0.0725 + args.holder_clear, 0.012
    _zt = float(_pp[2])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for _nm, (_cx, _cy, _sx, _sy) in {'xp': (_hx + _t / 2, 0, _t, 2 * _hy + 2 * _t), 'xn': (-_hx - _t / 2, 0, _t, 2 * _hy + 2 * _t),
                                          'yp': (0, _hy + _t / 2, 2 * _hx, _t), 'yn': (0, -_hy - _t / 2, 2 * _hx, _t)}.items():
            _c = np.array(_pp, float) + _fx * _cx + _fy * _cy
            _W = Gf.Matrix4d(1.0)
            for _r, _v in enumerate((_fx * _sx, _fy * _sy, np.array([0.0, 0.0, args.holder_h]))):
                _W.SetRow(_r, Gf.Vec4d(float(_v[0]), float(_v[1]), float(_v[2]), 0.0))
            _W.SetRow(3, Gf.Vec4d(float(_c[0]), float(_c[1]), _zt + args.holder_h / 2, 1.0))
            _cube = UsdGeom.Cube.Define(stage, f'/World/holder_{_nm}')
            _cube.CreateSizeAttr(1.0)
            _xf = UsdGeom.Xformable(_cube)
            _xf.ClearXformOpOrder()
            _xf.AddTransformOp().Set(_W)
            _cube.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.35, 0.1)])
            UsdPhysics.CollisionAPI.Apply(_cube.GetPrim())
    step(60, render=False)
    log(f'거치대 턱 설치: 높이 {args.holder_h * 1000:.0f} mm · 여유 {args.holder_clear * 1000:.0f} mm')
if args.record > 0:
    _tg = np.array([base_xy[0] - 0.1, 0.5 * (base_xy[1] + p0_item[1]) + 0.3, 0.95])
    rec_init(_tg, _tg + np.array([2.9, -0.4, 1.5]))

result = {'item': args.item, 'slot': slot_name, 'args': vars(args), 'verdict': 'FAIL', 'reason': None,
          'gt_item_init': p0_item.tolist(), 'stages': {}}


def finish(reason=None):
    result['reason'] = reason
    if reason is None:
        result['verdict'] = 'PASS'
    result['sim_time_s'] = round(sim_t[0], 3)
    (OUT / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False, default=float))
    log(f'RESULT: {result["verdict"]} reason={reason}')
    LOG.close()
    if args.gui:
        for _ in range(600):
            app.update()
    app.close()
    sys.exit(0 if reason is None else 1)




def snap(tag, eye, at):
    try:
        from isaacsim.core.utils.viewports import set_camera_view
        cam_p = f'/World/hook_cam_{tag}'
        c = UsdGeom.Camera.Define(stage, cam_p)
        c.CreateFocalLengthAttr(18.0)
        rp2 = rep.create.render_product(cam_p, (1024, 640))
        set_camera_view(eye=list(map(float, eye)), target=list(map(float, at)), camera_prim_path=cam_p)
        an = rep.AnnotatorRegistry.get_annotator('rgb')
        an.attach([rp2])
        for _ in range(8):
            world.step(render=True)
        Image.fromarray(np.asarray(an.get_data())[..., :3].astype(np.uint8)).save(OUT / f'{tag}.png')
    except Exception as exc:  # noqa: BLE001
        log(f'capture {tag} skipped: {exc}')

# ── 기준 자세 ────────────────────────────────────────────────────────────
base_w = world_pose(f'{RP}/base_link') or world_pose(rcfg['prim'])
base_yaw_q = np.array([math.cos(yaw_r / 2), 0, 0, math.sin(yaw_r / 2)])
down_q = q_mul(base_yaw_q, np.array(cfg['arm']['grasp_quat'], float))
rprim = rcfg['prim']


def tcp_frame_vectors():
    """TCP 프레임 안에서 접근축 · 닫힘축(왼→오른 패드) · 패드 위치."""
    p_tcp, q_tcp = world_pose(rcfg['tcp_prim'])
    R = _quat_to_rotm(q_tcp)
    pl = np.array(world_pose(f'{rprim}/gripper_left_inner_finger_pad')[0])
    pr = np.array(world_pose(f'{rprim}/gripper_right_inner_finger_pad')[0])
    pg = np.array(world_pose(f'{rprim}/gripper_robotiq_140_base_link')[0])
    close = R.T @ (pr - pl)
    close /= np.linalg.norm(close)
    app_ = R.T @ (np.array(p_tcp) - pg)
    app_ -= np.dot(app_, close) * close
    app_ /= np.linalg.norm(app_)
    return app_, close, R.T @ (pl - np.array(p_tcp)), R.T @ (pr - np.array(p_tcp))


# ── 1) 관찰 자세 · 손목 카메라 ───────────────────────────────────────────
if not run('open', lambda: motion.gripper(False), 10):
    finish('gripper_open_failed')
table_z_guess = 0.80
from arm_link import _TABLE_CLEAR_Q  # noqa: E402
if not run('table_clear', lambda: motion.goto_joints(_TABLE_CLEAR_Q), 20):
    finish('table_clear_failed')
obs_pos = np.array([store_xy[0], store_xy[1], table_z_guess + 0.55]) - np.append(fwd * 0.12, 0)
p_tc, q_tc = world_pose(rcfg['tcp_prim'])
log(f'table_clear TCP={np.round(p_tc, 3).tolist()} q={np.round(q_tc, 3).tolist()} · down_q={np.round(down_q, 3).tolist()} '
    f'reach(down_q)={motion.can_reach(obs_pos, down_q)} reach(q_tc)={motion.can_reach(obs_pos, np.array(q_tc))}')
if not motion.can_reach(obs_pos, down_q) and motion.can_reach(obs_pos, np.array(q_tc)):
    down_q = np.array(q_tc, float)
if not run('observe', lambda: motion.goto(obs_pos, down_q), 20):
    finish('observe_unreachable')
step(30)

cam_path = f'{rprim}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
cam_prim = stage.GetPrimAtPath(cam_path)
if not cam_prim.IsValid():
    cands = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(rprim)) if p.IsA(UsdGeom.Camera)]
    log(f'카메라 후보: {cands}')
    cam_path = next((c for c in cands if 'Color' in c), cands[0] if cands else None)
    cam_prim = stage.GetPrimAtPath(cam_path)
W, H = args.res
rp = rep.create.render_product(cam_path, (W, H))
ann_d = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
ann_c = rep.AnnotatorRegistry.get_annotator('rgb')
ann_d.attach([rp])
ann_c.attach([rp])
for _ in range(6):
    step(1, render=True)
depth = np.asarray(ann_d.get_data(), np.float32)
rgb = np.asarray(ann_c.get_data())
if depth.size == 0:
    finish('no_depth')
Image.fromarray(rgb[..., :3].astype(np.uint8)).save(OUT / 'wrist_rgb.png')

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
hz, edges = np.histogram(obj[:, 2], bins=np.arange(z_table, obj[:, 2].max() + 0.01, 0.005))
z_top = float(np.percentile(obj[:, 2], 99.5))
if args.body_grasp:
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
else:
    # 몸통 윗면 = 바 높이보다 4 cm 이상 낮은 층 중 점이 가장 많은 층
    lower = edges[:-1] < z_top - 0.04
    z_shell = float(edges[:-1][lower][np.argmax(hz[lower])] + 0.0025)
    bar = obj[obj[:, 2] > z_shell + 0.5 * (z_top - z_shell)]
    if len(bar) < 30:
        finish(f'cv_no_handle (n={len(bar)})')
    c_bar = bar[:, :2].mean(0)
    evals, evecs = np.linalg.eigh(np.cov((bar[:, :2] - c_bar).T))
    u_bar = evecs[:, 1]
    proj = (bar[:, :2] - c_bar) @ u_bar
    bar_len = float(np.percentile(proj, 99) - np.percentile(proj, 1))
    c_bar = c_bar + u_bar * float(np.percentile(proj, 99) + np.percentile(proj, 1)) / 2   # 평균 대신 양 끝 중점 (점 밀도 치우침 제거)
    bar_wid = float(np.ptp((bar[:, :2] - c_bar) @ evecs[:, 0]))
    # 바 중심 재계산: 윗면 층(최상단 7 mm)만 사용 → 손잡이 기둥 윗면(바보다 낮고 y 폭이 넓음)과 카메라 쪽 옆면 점이 중심을 한쪽으로 끌지 않게 함
    top_band = bar[bar[:, 2] > z_top - 0.007]
    cv_center_raw = c_bar.copy()
    if len(top_band) >= 30:
        n_perp = evecs[:, 0]
        pa = (top_band[:, :2] - c_bar) @ u_bar
        pp = (top_band[:, :2] - c_bar) @ n_perp
        c_bar = c_bar + u_bar * float(np.percentile(pa, 99) + np.percentile(pa, 1)) / 2 + n_perp * float(np.percentile(pp, 99) + np.percentile(pp, 1)) / 2
        bar_wid_top = float(np.percentile(pp, 99) - np.percentile(pp, 1))
    else:
        bar_wid_top = float('nan')
body = obj[obj[:, 2] < z_shell + 0.01]
body_c = body[:, :2].mean(0) if len(body) else c_bar
z_hook = z_shell + args.hook_frac * (z_top - z_shell)
cv = {'z_table': z_table, 'z_shell_top': z_shell, 'z_bar_top': z_top, 'bar_center_xy': c_bar.tolist(),
      'bar_axis_xy': u_bar.tolist(), 'bar_len': bar_len, 'bar_width': bar_wid, 'z_hook': z_hook,
      'window_h_est': z_top - z_shell - bar_wid, 'n_obj': int(len(obj)), 'n_bar': int(len(bar)),
      'body_center_xy': body_c.tolist(), 'bar_center_raw_xy': cv_center_raw.tolist(), 'bar_width_top': bar_wid_top, 'n_top': int(len(top_band))}
result['cv'] = cv
log('CV: ' + ', '.join(f'{k}={np.round(v, 3).tolist() if isinstance(v, list) else round(v, 3)}' for k, v in cv.items()))
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    ax[0].scatter(obj[:, 0], obj[:, 1], c=obj[:, 2], s=1, cmap='viridis')
    ax[0].scatter(bar[:, 0], bar[:, 1], s=1, c='r', label=f'bar n={len(bar)}')
    ax[0].plot(*np.array([c_bar - u_bar * bar_len / 2, c_bar + u_bar * bar_len / 2]).T, 'k-', lw=2)
    ax[0].set_aspect('equal'); ax[0].set_title('top-view points (world xy, m)'); ax[0].legend()
    ax[1].hist(obj[:, 2] - z_table, bins=60)
    for z, lab, col in ((z_shell, 'shell top', 'tab:green'), (z_top, 'bar top', 'tab:red'), (z_hook, 'hook', 'k')):
        ax[1].axvline(z - z_table, ls='--', color=col, label=lab)
    ax[1].set_xlabel('height above table (m)'); ax[1].set_ylabel('points'); ax[1].legend()
    fig.tight_layout(); fig.savefig(OUT / 'cv_handle.png', dpi=110); plt.close(fig)
except Exception as exc:  # noqa: BLE001
    log(f'plot skipped: {exc}')

# ── 5) 판정 ──────────────────────────────────────────────────────────────
def judge(released_ok):
    pf, qf, tf = item_state()
    Ri = _quat_to_rotm(qf)
    yaw_err = math.degrees(math.acos(min(1.0, abs(float(np.dot(Ri[:2, 0] / np.linalg.norm(Ri[:2, 0]), slot_x[:2] / np.linalg.norm(slot_x[:2])))))))
    xy_err = float(np.linalg.norm(pf[:2] - sp[:2]))
    z_err = float(pf[2] - z_slot)                            # 상자 원점 = 바닥 중앙
    final = {'item': pf.tolist(), 'slot_center': sp.tolist(), 'xy_err_m': xy_err, 'z_err_m': z_err,
             'tilt_deg': tf, 'yaw_err_deg': yaw_err}
    if occ_prim:
        po = np.array(world_pose(resolve_rigid_body_path(occ_prim))[0])
        so = np.array(world_pose(slots[args.occupied])[0])
        final['neighbour_shift_m'] = float(np.linalg.norm(po - so - np.array([0, 0, 0])) )
        log(f'이웃 상자 변위 {final["neighbour_shift_m"]:.3f} m')
    result['final'] = final
    log(f'final: xy오차 {xy_err:.3f} m · z오차 {z_err:.3f} m · 기울기 {tf:.1f}° · yaw오차 {yaw_err:.1f}°')
    for vname, (eye, at) in {
        'iso': (chassis_c + np.array([1.4, 1.4, 1.6]), chassis_c + np.array([0, 0, 0.6])),
        'top': (sp + np.array([0.001, 0, 1.6]), sp),
    }.items():
        try:
            cam_p = f'/World/hook_cam_{vname}'
            c = UsdGeom.Camera.Define(stage, cam_p)
            c.CreateFocalLengthAttr(18.0)
            from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
            rp2 = rep.create.render_product(cam_p, (1024, 640))
            set_camera_view(eye=list(map(float, eye)), target=list(map(float, at)), camera_prim_path=cam_p)
            a2n = rep.AnnotatorRegistry.get_annotator('rgb')
            a2n.attach([rp2])
            for _ in range(8):
                step(1, render=True)
            Image.fromarray(np.asarray(a2n.get_data())[..., :3].astype(np.uint8)).save(OUT / f'final_{vname}.png')
        except Exception as exc:  # noqa: BLE001
            log(f'capture {vname} skipped: {exc}')
    result['released'] = released_ok
    if not released_ok:
        finish('retreat_failed')
    if xy_err > 0.03:
        finish('placed_off_center')
    if tf > 5.0:
        finish('placed_tilted')
    if abs(z_err) > 0.015:
        finish('not_seated')
    finish(None)

# ── 위에서 집기 (--topdown) ─────────────────────────────────────────────
if args.topdown:
    z_top_cv = result['cv']['z_bar_top']
    bar_ctr = np.array([c_bar[0], c_bar[1], z_top_cv - (args.body_grip_depth if args.body_grasp else 0.5 * args.bar_thick)])
    GT_Z = float(bar_ctr[2] - p0_item[2])                                          # 상자 로컬 좌표에서 잡는 점의 높이 (진단용 GT)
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
    if REC['on'] and args.record_close:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=list(map(float, bar_ctr + np.array([0.45, 0.40, 0.22]))), target=list(map(float, bar_ctr + np.array([0, 0.0, 0.04]))),
                        camera_prim_path='/World/hook_cam_rec')
    result['topdown_plan'] = {'psi0_deg': math.degrees(psi0), 'bar_center': bar_ctr.tolist()}
    log(f'위에서 집기: 바 중심 {np.round(bar_ctr, 3).tolist()} · 닫힘축 방위 {math.degrees(psi0):.0f}°')
    try:
        log('  IK 프레임: ' + ','.join(motion.ik.get_all_frame_names()))
    except Exception as exc:  # noqa: BLE001
        log(f'  IK 프레임 조회 실패: {exc}')
    log(f'  현재 관절(deg): {np.round(np.rad2deg(motion._positions(motion.arm)), 0).tolist()}')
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

    if args.probe_pad:
        for pr_ in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()):
            if pr_.HasAPI(UsdPhysics.CollisionAPI) or pr_.GetName() in ('GripBar',):
                ma = UsdPhysics.MeshCollisionAPI(pr_)
                log(f'  [probe] {pr_.GetPath()} type={pr_.GetTypeName()} collEnabled={UsdPhysics.CollisionAPI(pr_).GetCollisionEnabledAttr().Get()} '
                    f'approx={ma.GetApproximationAttr().Get() if ma else None} filtered={[str(t) for t in UsdPhysics.FilteredPairsAPI(pr_).GetFilteredPairsRel().GetTargets()] if pr_.HasAPI(UsdPhysics.FilteredPairsAPI) else None}')
        def mat_info(pr_):
            try:
                m_ = UsdShade.MaterialBindingAPI(pr_).ComputeBoundMaterial('physics')[0]
                if not m_ or not m_.GetPrim().IsValid():
                    m_ = UsdShade.MaterialBindingAPI(pr_).ComputeBoundMaterial()[0]
                if not m_ or not m_.GetPrim().IsValid():
                    return 'material 없음(기본값)'
                mp_ = m_.GetPrim()
                ma_ = UsdPhysics.MaterialAPI(mp_)
                from pxr import PhysxSchema as _PS
                px_ = _PS.PhysxMaterialAPI(mp_)
                return (f'{mp_.GetPath()} static={ma_.GetStaticFrictionAttr().Get() if ma_ else None} dyn={ma_.GetDynamicFrictionAttr().Get() if ma_ else None} '
                        f'combine={px_.GetFrictionCombineModeAttr().Get() if px_ else None} compliantK={px_.GetCompliantContactStiffnessAttr().Get() if px_ else None}')
            except Exception as exc:  # noqa: BLE001
                return f'조회실패 {exc}'

        log(f'  [probe-mat] GripBar: {mat_info(stage.GetPrimAtPath(item_prim + "/GripBar"))}')
        log(f'  [probe-mat] Shell: {mat_info(stage.GetPrimAtPath(item_prim + "/Shell"))}')
        for sd_ in ('left', 'right'):
            pad_ = stage.GetPrimAtPath(f'{rprim}/gripper_{sd_}_inner_finger_pad')
            for pr_ in Usd.PrimRange(pad_, Usd.TraverseInstanceProxies()):
                if pr_.HasAPI(UsdPhysics.CollisionAPI):
                    log(f'  [probe-mat] {sd_} {pr_.GetName()}: {mat_info(pr_)}')
            for pr_ in Usd.PrimRange(pad_, Usd.TraverseInstanceProxies()):
                if pr_.HasAPI(UsdPhysics.CollisionAPI):
                    ma = UsdPhysics.MeshCollisionAPI(pr_)
                    log(f'  [probe] {pr_.GetPath()} type={pr_.GetTypeName()} collEnabled={UsdPhysics.CollisionAPI(pr_).GetCollisionEnabledAttr().Get()} '
                        f'approx={ma.GetApproximationAttr().Get() if ma else None}')
            fp_ = UsdPhysics.FilteredPairsAPI(pad_) if pad_.HasAPI(UsdPhysics.FilteredPairsAPI) else None
            log(f'  [probe] {sd_} pad filteredPairs={[str(t) for t in fp_.GetFilteredPairsRel().GetTargets()][:6] if fp_ else None}')
    if args.probe_pad:
        n_fp = 0
        for pr_ in stage.Traverse():
            if pr_.HasAPI(UsdPhysics.FilteredPairsAPI):
                tg_ = [str(t) for t in UsdPhysics.FilteredPairsAPI(pr_).GetFilteredPairsRel().GetTargets()]
                n_fp += 1
                if any(('items' in t or 'toolbox' in t.lower()) for t in tg_) or 'toolbox' in str(pr_.GetPath()).lower() or '/items/' in str(pr_.GetPath()):
                    log(f'  [probe-fp] {pr_.GetPath()} -> {tg_[:6]}')
        log(f'  [probe-fp] FilteredPairs 보유 prim 총 {n_fp}개')
        for pr_ in stage.Traverse():
            if pr_.HasAPI(UsdPhysics.CollisionAPI) and pr_.HasAttribute('physxCollision:collisionGroup'):
                log(f'  [probe-cg] {pr_.GetPath()}')
        cg_ = [str(pr_.GetPath()) for pr_ in stage.Traverse() if pr_.IsA(UsdPhysics.CollisionGroup)]
        log(f'  [probe-cg] CollisionGroup prim: {cg_[:6]}')
    P_open = bar_ctr + np.array([0, 0, args.td_up + args.td_dz])           # 열린 패드 중심 (닫히며 td_dz 만큼 내려감)
    for name, P, to in (('td_pre_high', bar_ctr + np.array([0, 0, 0.24]), 25), ('td_pre', P_open + np.array([0, 0, 0.10]), 15),
                        ('td_down', P_open, 15)):
        pos, q = td_tcp(P, psi0, mid_open)
        if name == 'td_pre_high' and args.elbow_up:
            sol_up = td_ik_elbow_up(pos, q)
            log(f'  팔꿈치 위쪽 해: {None if sol_up is None else np.round(np.rad2deg(sol_up), 0).tolist()}')
            if sol_up is not None:
                run('td_pre_high_joint', lambda sol_up=sol_up: motion.goto_joints(sol_up), 30)
        if not run(name, lambda pos=pos, q=q: motion.goto(pos, q), to):
            finish(f'{name}_failed')
        p_c, _, t_c = item_state()
        log(f'  [{name}] 관절(deg): {np.round(np.rad2deg(motion._positions(motion.arm)), 0).tolist()}')
        lk = {}
        for pr_ in Usd.PrimRange(stage.GetPrimAtPath(rprim)):
            nm_ = pr_.GetName()
            if nm_.endswith('_link') and any(k in nm_ for k in ('shoulder', 'upper_arm', 'forearm', 'wrist')) and nm_ not in lk:
                lk[nm_] = np.array(world_pose(str(pr_.GetPath()))[0])
        log(f'  [{name}] 상자 이동 {np.round(p_c - p0_item, 3).tolist()} 기울기 {t_c:.1f}° · 링크-바 거리(m) '
            + ' '.join(f'{k.replace("_link", "")}={np.linalg.norm(v - bar_ctr):.2f}/z{v[2] - bar_ctr[2]:+.2f}' for k, v in lk.items()))
    step(60)
    def gt_report(tag):
        _pi, _qi = world_pose(rb_item)
        _bar_gt = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
        _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
        _cw = (_pr - _pl) / np.linalg.norm(_pr - _pl)
        log(f'  [GT {tag}] 패드 중심 간격 {np.linalg.norm(_pr - _pl) * 1000:.0f} mm · 바→왼패드 {np.dot(_bar_gt - _pl, _cw) * 1000:+.0f} mm · '
            f'오른패드→바 {np.dot(_pr - _bar_gt, _cw) * 1000:+.0f} mm · 높이차(바-패드중심) {(_bar_gt[2] - 0.5 * (_pl[2] + _pr[2])) * 1000:+.0f} mm · '
            f'바축 {np.dot(_bar_gt - 0.5 * (_pl + _pr), np.append(u_bar, 0.0)) * 1000:+.0f} mm · 닫힘축 z차 {(_pr[2] - _pl[2]) * 1000:+.1f} mm')

    def bbox_report(tag):
        bc_ = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
        out = []
        for nm_, path_ in (('바', f'{item_prim}/GripBar'), ('왼패드', f'{RP}/gripper_left_inner_finger_pad/collisions/mesh_0/box'),
                           ('오른패드', f'{RP}/gripper_right_inner_finger_pad/collisions/mesh_0/box')):
            pr_ = stage.GetPrimAtPath(path_)
            if not pr_.IsValid():
                out.append(f'{nm_}: 없음')
                continue
            r_ = bc_.ComputeWorldBound(pr_).ComputeAlignedRange()
            lo_, hi_ = np.array(r_.GetMin()), np.array(r_.GetMax())
            out.append(f'{nm_} 중심 {np.round((lo_ + hi_) / 2, 3).tolist()} 크기 {np.round((hi_ - lo_) * 1000, 0).tolist()} mm')
        log(f'  [BBOX {tag}] ' + ' | '.join(out))

    bbox_report('닫기 전')
    def eff_str():
        try:
            e_ = motion.robot.get_measured_joint_efforts(joint_indices=motion.finger)
            e_ = np.asarray(e_.numpy() if hasattr(e_, 'numpy') else e_).reshape(-1)
            return str(np.round(e_[:2], 1).tolist())
        except Exception as exc:  # noqa: BLE001
            return f'n/a({type(exc).__name__})'

    gt_report('닫기 전')
    _cnt = [0]

    def clamp_fn():
        r_ = motion.gripper(True)
        _cnt[0] += 1
        if args.probe_pad and _cnt[0] % 12 == 1:
            _pi, _qi = world_pose(rb_item)
            _bar = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
            _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
            _cw = (_pr - _pl) / np.linalg.norm(_pr - _pl)
            log(f'    clamp t={_cnt[0]:3d} 관절 {np.rad2deg(motion._positions(motion.finger)[0]):5.1f}° 왼패드 {np.dot(_pl - _bar, _cw) * 1000:+6.1f} 오른패드 {np.dot(_pr - _bar, _cw) * 1000:+6.1f} mm(바중심 기준) '
                f'높이차 {(0.5 * (_pl[2] + _pr[2]) - _bar[2]) * 1000:+5.1f} mm 상자이동 {np.round((np.array(_pi) - p0_item) * 1000, 1).tolist()} 기울기 {item_state()[2]:.1f}° 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})} ({r_})')
        return r_

    if not run('td_clamp', clamp_fn, 10):
        finish('clamp_failed')
    step(60)
    if args.td_squeeze > 0:
        _tgt = np.array(motion.closed, float).copy()
        _cap = float(min(float(motion.close_threshold), 0.643))
        _ratio = (_cap + math.radians(args.td_squeeze) - float(motion.opened[0])) / max(1e-6, float(motion.closed[0] - motion.opened[0]))
        _cmd = np.array(motion.opened, float) + _ratio * (np.array(motion.closed, float) - np.array(motion.opened, float))
        motion.grip_hold = float(_cap + math.radians(args.td_squeeze))
        motion._finger_direct(_cmd)
        log(f'  조임 보강: 손가락 목표 {np.rad2deg(motion.grip_hold):.1f}° (상한 {np.rad2deg(_cap):.1f}° + {args.td_squeeze:.0f}°) · closed={np.round(np.rad2deg(np.array(motion.closed, float)), 1).tolist()}')
        step(60)
    gt_report('닫은 후')
    bbox_report('닫은 후')
    pl2, pr2 = pad_centers_tcp()
    mid_closed = 0.5 * (pl2 + pr2)
    gap_closed = float(np.linalg.norm(pr2 - pl2))
    p_t, q_t = world_pose(rcfg['tcp_prim'])
    mid_w = np.array(p_t) + _quat_to_rotm(q_t) @ mid_closed
    log(f'위에서 집기 클램프: 패드 간격 {gap_closed * 1000:.0f} mm · 닫힌 패드 중심 - 바 중심 = {np.round(mid_w - bar_ctr, 3).tolist()}')
    try:
        _pi, _qi = world_pose(rb_item)
        _bar_gt = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])          # 판정용 GT 바 중심 (상자 로컬 z 0.3425)
        _R_t = _quat_to_rotm(q_t)
        _pl_w = np.array(p_t) + _R_t @ pl2
        _pr_w = np.array(p_t) + _R_t @ pr2
        _cw = (_pr_w - _pl_w) / np.linalg.norm(_pr_w - _pl_w)
        log(f'  [GT] 손가락 관절 {np.round(np.rad2deg(motion._positions(motion.finger)), 1).tolist()}° (빈 손 닫힘 상한 ≈ 36.9°) · '
            f'바(GT)→왼패드 {np.dot(_bar_gt - _pl_w, _cw) * 1000:+.1f} mm · 오른패드→바 {np.dot(_pr_w - _bar_gt, _cw) * 1000:+.1f} mm · '
            f'바-패드중심 높이차 {(_bar_gt[2] - 0.5 * (_pl_w[2] + _pr_w[2])) * 1000:+.1f} mm · 바축방향 {np.dot(_bar_gt - 0.5 * (_pl_w + _pr_w), np.append(u_bar, 0.0)) * 1000:+.1f} mm')
    except Exception as exc:  # noqa: BLE001
        log(f'  [GT] 진단 실패: {exc}')
    result['topdown_clamp'] = {'pad_gap_m': gap_closed, 'mid_minus_bar_m': (mid_w - bar_ctr).tolist()}
    motion._gripping = True
    pos, q = td_tcp(bar_ctr + np.array([0, 0, args.td_up + args.lift]), psi0, mid_closed)
    _lc = [0]

    def lift_fn():
        r_ = motion.goto(pos, q)
        _lc[0] += 1
        if args.probe_pad and _lc[0] % 24 == 1:
            _pi, _qi = world_pose(rb_item)
            _bar = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
            _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
            _cw = (_pr - _pl) / np.linalg.norm(_pr - _pl)
            log(f'    lift t={_lc[0]:3d} 관절 {np.rad2deg(motion._positions(motion.finger)[0]):5.1f}° (목표 {np.rad2deg(motion.grip_hold) if getattr(motion, "grip_hold", None) is not None else float("nan"):5.1f}°) '
                f'왼패드 {np.dot(_pl - _bar, _cw) * 1000:+6.1f} 오른패드 {np.dot(_pr - _bar, _cw) * 1000:+6.1f} mm · 패드중심-바 높이 {(0.5 * (_pl[2] + _pr[2]) - _bar[2]) * 1000:+6.1f} mm · 상자 z {(np.array(_pi)[2] - p0_item[2]) * 1000:+6.1f} mm · 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
        return r_

    if not run('td_lift', lift_fn, 20):
        finish('lift_failed')
    if args.probe_pad:
        for _i in range(16):
            step(10)
            _pi, _qi = world_pose(rb_item)
            _tc, _ = world_pose(rcfg['tcp_prim'])
            log(f'    after-lift +{(_i + 1) * 10:3d}step 상자 z {(np.array(_pi)[2] - p0_item[2]) * 1000:+6.1f} mm 기울기 {item_state()[2]:5.1f}° 손가락 {np.rad2deg(motion._positions(motion.finger)[0]):5.1f}° '
                f'TCP z {_tc[2] - bar_ctr[2]:+.3f} 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
    step(120)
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
    chassis_c = np.array(world_pose(f'{rprim}/chassis_link')[0])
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
    import robot_hardware as _rh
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
            step()
        t1 = sim_t[0]
        while sim_t[0] - t1 < 2.0 and float(np.max(np.abs(np.array(motion._positions(motion.arm)) - qs[-1]))) > math.radians(1.5):
            motion._plan_to(qs[-1])
            step()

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
                    _play_path(_chain)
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
            if args.trace_slot and name == 'slot_down' and _wc[0] == 1:
                _bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy])
                _ped = stage.GetPrimAtPath(slots[slot_name]).GetParent()
                log(f'    [geom] 홈 중심 {np.round(sp, 4).tolist()} · 홈 x축 {np.round(slot_x, 3).tolist()} y축 {np.round(slot_y, 3).tolist()}')
                for _c in Usd.PrimRange(_ped):
                    if _c.IsA(UsdGeom.Gprim) and (_c.GetName().startswith(('layer', 'chamfer_toolbox_A', 'block'))):
                        _r = _bc.ComputeWorldBound(_c).ComputeAlignedRange()
                        log(f'    [geom] {_c.GetName():24s} min {np.round(np.array(_r.GetMin()), 3).tolist()} max {np.round(np.array(_r.GetMax()), 3).tolist()}')
                _Ms = UsdGeom.Xformable(stage.GetPrimAtPath(slots[slot_name])).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
                for _c in Usd.PrimRange(_ped):
                    if _c.IsA(UsdGeom.Mesh) and _c.GetName().startswith(('layer0', 'layer1', 'layer2', 'chamfer_toolbox_A')):
                        _Mc = UsdGeom.Xformable(_c).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                        _pl = np.array([list(_Ms.Transform(_Mc.Transform(Gf.Vec3d(*map(float, q))))) for q in UsdGeom.Mesh(_c).GetPointsAttr().Get()])
                        log(f'    [geom-local] {_c.GetName():24s} 홈 로컬 x(긴변) {_pl[:, 0].min() * 1000:+7.1f}~{_pl[:, 0].max() * 1000:+7.1f}  y(짧은변) {_pl[:, 1].min() * 1000:+7.1f}~{_pl[:, 1].max() * 1000:+7.1f}  z {_pl[:, 2].min() * 1000:+6.1f}~{_pl[:, 2].max() * 1000:+6.1f} mm')
                for _c in Usd.PrimRange(stage.GetPrimAtPath(item_prim), Usd.TraverseInstanceProxies()):
                    if _c.HasAPI(UsdPhysics.CollisionAPI):
                        _Mc = UsdGeom.Xformable(_c).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                        _pts = UsdGeom.Mesh(_c).GetPointsAttr().Get() if _c.IsA(UsdGeom.Mesh) else None
                        _pl = np.array([list(_Ms.Transform(_Mc.Transform(Gf.Vec3d(*map(float, q))))) for q in _pts]) if _pts else np.zeros((1, 3))
                        _en = UsdPhysics.CollisionAPI(_c).GetCollisionEnabledAttr().Get()
                        _ap = _c.GetAttribute('physics:approximation').Get() if _c.HasAttribute('physics:approximation') else None
                        log(f'    [item-coll] {_c.GetPath()} type={_c.GetTypeName()} enabled={_en} approx={_ap} 홈 로컬 x {_pl[:, 0].min() * 1000:+7.1f}~{_pl[:, 0].max() * 1000:+7.1f} y {_pl[:, 1].min() * 1000:+7.1f}~{_pl[:, 1].max() * 1000:+7.1f} z {_pl[:, 2].min() * 1000:+7.1f}~{_pl[:, 2].max() * 1000:+7.1f}')
                _sw = lambda v: np.round(np.array(v) * 1000, 1).tolist()
                log(f'    [slot-pose] world_pose(slot) 월드 mm {_sw(world_pose(slots[slot_name])[0])} | USD slot xform 월드 mm {_sw(UsdGeom.Xformable(stage.GetPrimAtPath(slots[slot_name])).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())} | 훅이 쓴 sp {_sw(sp)}')
                _wp = np.array(world_pose(rb_item)[0], float)
                _slc = lambda v: np.round(np.array(_Ms.Transform(Gf.Vec3d(*map(float, v)))) * 1000, 1).tolist()
                log(f'    [item-pose] rb_item={rb_item} world_pose→홈로컬 {_slc(_wp)} | USD item xform {_slc(UsdGeom.Xformable(stage.GetPrimAtPath(item_prim)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())} | USD Shell xform {_slc(UsdGeom.Xformable(stage.GetPrimAtPath(item_prim + "/Shell")).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())} | item_state {_slc(item_state()[0])}')
                _r = _bc.ComputeWorldBound(stage.GetPrimAtPath(item_prim + '/Shell')).ComputeAlignedRange()
                log(f'    [geom] 상자 Shell min {np.round(np.array(_r.GetMin()), 3).tolist()} max {np.round(np.array(_r.GetMax()), 3).tolist()}')
            if args.trace_slot and name in ('slot_above', 'slot_down') and _wc[0] % 12 == 1:
                _pi, _qi = world_pose(rb_item)
                _d = np.array(_pi, float) - sp
                _tc = world_pose(rcfg['tcp_prim'])[0]
                _sl = np.array(world_pose(slots[slot_name])[0], float)
                log(f'    {name} t={_wc[0]:3d} 홈 실시간-계획 {np.round((_sl - sp) * 1000, 1).tolist()} mm · TCP z {_tc[2]:.3f} 상자-홈 긴변 {np.dot(_d, slot_x) * 1000:+6.1f} 짧은변 {np.dot(_d, slot_y) * 1000:+6.1f} 높이 {_d[2] * 1000:+6.1f} mm '
                    f'기울기 {item_state()[2]:5.1f}° 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
                if CF.get('pt'):
                    _Mi = np.linalg.inv(np.array(UsdGeom.Xformable(stage.GetPrimAtPath(slots[slot_name])).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T)
                    for _k, _pt in CF['pt'].items():
                        _lp = (_Mi @ np.append(_pt, 1.0))[:3] * 1000
                        log(f'      접촉점 {_k}: 홈 로컬 x(긴변) {_lp[0]:+7.1f} y(짧은변) {_lp[1]:+7.1f} z {_lp[2]:+7.1f} mm')
                    CF['pt'] = {}
            if args.probe_pad and name == 'td_carry_up' and _wc[0] % 24 == 1:
                _pi, _qi = world_pose(rb_item)
                _tc = world_pose(rcfg['tcp_prim'])[0]
                _pl, _pr = [pad_world(g_)[0] for g_ in (_g_l, _g_r)]
                _bar = np.array(_pi, float) + _quat_to_rotm(_qi) @ np.array([0.0, 0.0, GT_Z])
                log(f'    carry_up t={_wc[0]:3d} TCP z {_tc[2] - bar_ctr[2]:+.3f} 상자 z {(np.array(_pi)[2] - p0_item[2]) * 1000:+6.1f} mm 기울기 {item_state()[2]:5.1f}° '
                    f'패드중심-바 높이 {(0.5 * (_pl[2] + _pr[2]) - _bar[2]) * 1000:+5.1f} mm 접촉력N {({k: round(v, 1) for k, v in CF["f"].items()})}')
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
                step()
            if ok_:
                p_c, _, t_c = item_state()
                if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
                    finish(f'dropped_during_{name}')
                continue
        ok_ = run(name, wp_fn, 20 if name != 'slot_down' else 5)
        if not ok_ and name == 'slot_down' and args.search_mm > 0:
            d = args.search_mm / 1000.0
            tries = [(+d, 0), (-d, 0), (0, +d), (0, -d), (+2 * d, 0), (-2 * d, 0), (0, +2 * d), (0, -2 * d)]
            for kk, (da, db) in enumerate(tries, 1):
                off = np.append(slot_y[:2] * da + slot_x[:2] * db, 0.0)
                _lo = np.array(world_pose(slots[slot_name])[0], float) - sp
                _lo[2] = 0.0
                if args.no_slot_track:
                    _lo[:] = 0.0
                run(f'search{kk}_up', lambda pos=pos, q=q, off=off, _lo=_lo: motion.goto(pos + _lo + off + np.array([0, 0, 0.03]), q), 5)
                ok_ = run(f'search{kk}_down', lambda pos=pos, q=q, off=off, _lo=_lo: motion.goto(pos + _lo + off, q), 5)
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
            break
        if not ok_:
            p_f, _, t_f = item_state()
            result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f}
            finish(f'{name}_failed')
        step(24 if name != 'slot_above' else 60)
        p_c, q_c, t_c = item_state()
        xb = _quat_to_rotm(q_c)[:2, 0]
        yaw_s = (math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2])))) + 90) % 180 - 90
        result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c, 'yaw_vs_slot_deg': yaw_s}
        log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}° · 홈 대비 yaw {yaw_s:+.1f}°')
        if p_c[2] < P[2] - z_bar_above_bottom - 0.25:
            finish(f'dropped_during_{name}')
    step(120)
    run('td_release', lambda: motion.gripper(False), 10)
    step(60)
    motion._gripping = False
    p_rel, q_rel = world_pose(rcfg['tcp_prim'])
    p_rel = np.array(p_rel, float)
    q_rel = np.array(q_rel, float)
    released_ok = run('td_retreat_up', lambda: motion.goto(p_rel + np.array([0, 0, 0.25]), q_rel), 15)
    p_c, _, t_c = item_state()
    result['stages']['td_retreat_up'] = {'item': p_c.tolist(), 'tilt_deg': t_c}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}°')
    step(240)
    judge(released_ok)

# ── 3) 걸기 자세: 접근 = 바에 수직 (로봇 쪽 → 상자), 닫힘축 = 수직 ─────────
ur_xy = np.array(world_pose(f'{rprim}/ur_base_link')[0][:2])
a_h = np.array([-u_bar[1], u_bar[0]])
if np.dot(a_h, c_bar - ur_xy) < 0:
    a_h = -a_h
tilt = math.radians(args.tilt_deg)
a_w = np.array([a_h[0] * math.cos(tilt), a_h[1] * math.cos(tilt), math.sin(tilt)])   # 손끝 위로
app_l, close_l, pad_l, pad_r = tcp_frame_vectors()
width_l = np.cross(app_l, close_l)
B_t = np.column_stack([app_l, close_l, width_l])


def hook_quat(aw, close_down):
    c_w = np.array([0.0, 0.0, -1.0 if close_down else 1.0])
    c_w -= np.dot(c_w, aw) * aw
    c_w /= np.linalg.norm(c_w)
    B_w = np.column_stack([aw, c_w, np.cross(aw, c_w)])
    return _rotm_to_quat(B_w @ B_t.T)


def hook_tcp(aw, q, along, dz=0.0):
    """아래 손가락 패드 중심이 (바 중심 + along*수평접근, z_hook + dz) 에 오도록 TCP 위치."""
    R = _quat_to_rotm(q)
    lo = pad_l if (R @ pad_l)[2] < (R @ pad_r)[2] else pad_r
    target = np.array([c_bar[0], c_bar[1], z_hook + dz]) + along * np.append(a_h, 0.0)
    return target - R @ lo


in_d = bar_wid / 2 + args.insert
plan_q = None
for close_down in (True, False):
    q = hook_quat(a_w, close_down)
    pts_chk = [hook_tcp(a_w, q, -0.15, 0.0), hook_tcp(a_w, q, in_d), hook_tcp(a_w, q, in_d, args.lift)]
    if all(motion.can_reach(p, q) for p in pts_chk):
        plan_q = q
        break
if plan_q is None:
    plan_q = hook_quat(a_w, True)
    log('WARN 걸기 자세 IK 사전확인 실패 · 그대로 시도')
result['hook_plan'] = {'approach_xy': a_h.tolist(), 'insert_m': in_d, 'tilt_deg': args.tilt_deg}

seq = [
    ('pre_high', lambda: motion.goto(hook_tcp(a_w, plan_q, -0.18, 0.10), plan_q), 25),
    ('pre', lambda: motion.goto(hook_tcp(a_w, plan_q, -0.12, 0.0), plan_q), 15),
    ('insert', lambda: motion.goto(hook_tcp(a_w, plan_q, in_d, 0.0), plan_q), 15),
]
for name, fn, to in seq:
    if not run(name, fn, to):
        finish(f'{name}_failed')
step(60)
lift_comp = 0.0
if args.clamp:
    if not run('clamp', lambda: motion.gripper(True), 10):
        finish('clamp_failed')
    lift_comp = max(0.0, (result['cv']['z_bar_top'] - args.bar_thick) - result['cv']['z_hook'])
    step(60)
    _, _, pl2, pr2 = tcp_frame_vectors()                  # 닫힌 손가락 패드 (TCP 프레임 · 로봇 자기 기구학)
    lo_old = pad_l if (_quat_to_rotm(plan_q) @ pad_l)[2] < (_quat_to_rotm(plan_q) @ pad_r)[2] else pad_r
    lo_new = pl2 if lo_old is pad_l else pr2
    d_app = float(np.dot(lo_new - lo_old, app_l))
    d_cls = float(np.linalg.norm(lo_new - lo_old - d_app * app_l))
    if args.probe_pad:
        bar_c = np.array([*result['cv']['bar_center_xy'], result['cv']['z_bar_top'] - 0.5 * args.bar_thick])
        for side_ in ('left', 'right'):
            gg = pad_geometry(side_)
            cc, ui, ut, uw = pad_world(gg) if False else (None, None, None, None)
            pp_, pq_ = world_pose(str(gg['pad'].GetPath()))
            Rp_ = _quat_to_rotm(pq_)
            cc = np.array(pp_) + Rp_ @ gg['c_loc']
            ui, ut, uw = Rp_ @ gg['u_in'], Rp_ @ gg['u_tip'], Rp_ @ gg['u_w']
            d = bar_c - cc
            log(f'PROBE {side_}: 패드 L(in,tip,w)=({gg["L_in"]:.3f},{gg["L_tip"]:.3f},{gg["L_w"]:.3f}) · 바(GT 높이) 패드좌표 in={np.dot(d, ui):+.3f} '
                f'tip={np.dot(d, ut):+.3f} w={np.dot(d, uw):+.3f} · 패드 윗면 z={cc[2]:.3f} 바 중심 z={bar_c[2]:.3f}')
    if args.probe_pad:
        bc_ = np.array([*result['cv']['bar_center_xy'], result['cv']['z_bar_top'] - 0.5 * args.bar_thick])
        ub_ = np.array([*u_bar, 0.0])
        snap('clamp_end', bc_ + ub_ * 0.55 + np.array([0, 0, 0.08]), bc_)
        snap('clamp_side', bc_ - np.append(a_h, 0.0) * 0.55 + np.array([0, 0, 0.12]), bc_)
        pi_, _ = world_pose(str(stage.GetPrimAtPath(f'{rprim}/gripper_left_inner_finger_pad').GetPath()))
        it_ = world_pose(rb_item)[0]
        log(f'PROBE 상자 원점 이동(초기 대비) {np.round(np.array(it_) - p0_item, 3).tolist()}')
    log(f'클램프 패드 이동: 접근축 {d_app:+.3f} m · 닫힘축 {d_cls:.3f} m')
    result['clamp_pad_shift'] = {'approach_m': d_app, 'closing_m': d_cls}
    pad_l, pad_r = pl2, pr2
    lift_comp = 0.0                                       # 닫힌 패드 기준으로 높이 재계산 (아래)
    log(f'클램프: 아래 손가락이 바 밑면까지 올라가며 상자 예상 상승 {lift_comp:.3f} m')
motion._gripping = True                                  # 운반 속도(느림) 사용 · 손가락은 열린 그대로
if not run('lift', lambda: motion.goto(hook_tcp(a_w, plan_q, in_d, args.lift), plan_q), 20):
    finish('lift_failed')
step(120)
p_l, _, tilt_l = item_state()
rise = float(p_l[2] - p0_item[2])
result['stages']['lift'] = {'rise_m': rise, 'tilt_deg': tilt_l}
log(f'lift: 상승 {rise:.3f} m · 기울기 {tilt_l:.1f}°')
if rise < 0.05:
    finish('hook_lift_failed')

# ── 4) 운반 → 홈 위 ──────────────────────────────────────────────────────
sp, sq = world_pose(slots[slot_name])
sp = np.array(sp, float)
Rs = _quat_to_rotm(sq)
slot_x = Rs[:, 0]                                        # 홈 긴 변 (차체 앞뒤)
slot_y = Rs[:, 1]
# 손가락(수평 접근)은 홈 긴 변에 수직 · 차체 바깥쪽에서 안쪽으로 (옆 홈 상자 손잡이를 피함)
chassis_c = np.array(world_pose(f'{rprim}/chassis_link')[0])
a2 = slot_y[:2] / np.linalg.norm(slot_y[:2])
if np.dot(a2, sp[:2] - chassis_c[:2]) < 0:
    a2 = -a2                                             # 바깥(=홈에서 먼 쪽)→ 안 방향이 되도록 a2 는 '들어가는' 방향
# 홈 중심이 차체 중심보다 바깥쪽이면 바깥에서 안으로 들어와야 하므로 접근 방향 = 안쪽
a2 = -a2
def _place_ok(a_dir):
    P = np.array([sp[0], sp[1], sp[2] + 0.30]) + np.append(a_dir * 0.05, 0)
    chk = [P + np.array([0, 0, 0.25]), P, P - np.append(a_dir * 0.20, 0), P - np.append(a_dir * 0.20, 0) + np.array([0, 0, 0.20])]
    q = hook_quat(np.array([a_dir[0], a_dir[1], 0.0]), True)
    R = _quat_to_rotm(q)
    lo = pad_l if (R @ pad_l)[2] < (R @ pad_r)[2] else pad_r
    return all(motion.can_reach(c - R @ lo, q) for c in chk)


if args.occupied and args.occupied != slot_name:
    occ_c = np.array(world_pose(slots[args.occupied])[0][:2])
    want = np.sign(np.dot(occ_c - sp[:2], a2)) or 1.0      # 손끝이 이웃 쪽 · 몸통/후퇴는 반대편
    if want < 0:
        a2 = -a2
    log(f'홈 접근: 이웃 {args.occupied} 반대편에서 진입 (도달 {"OK" if _place_ok(a2) else "NG"})')
elif not _place_ok(a2) and _place_ok(-a2):
    log('홈 접근: 바깥→안 방향 도달 불가 → 반대 방향 사용')
    a2 = -a2
if args.flip_place:
    a2 = -a2
    log('진단: 홈 접근 방향 반전')
result['place_approach_xy'] = a2.tolist()
a2_w = np.array([a2[0] * math.cos(tilt), a2[1] * math.cos(tilt), math.sin(tilt)])
# 상자 기준 손가락 위치(걸린 상태) 유지: 바 중심 = 홈 중심, 상자 바닥 = 홈 바닥
hook_above_bottom = z_hook - z_table                     # 걸 높이 - 상자 바닥 (CV)
c_bar = sp[:2]                                           # hook_tcp 재사용 (바 중심 → 홈 중심)
a_h = a2
q2 = None
for close_down in (True, False):
    q = hook_quat(a2_w, close_down)
    if all(motion.can_reach(hook_tcp(a2_w, q, in_d, d), q) for d in (args.carry_z, 0.02)):
        q2 = q
        break
if q2 is None:
    q2 = hook_quat(a2_w, True)
    log('WARN 홈 자세 IK 사전확인 실패 · 그대로 시도')
z_slot = float(sp[2])
z_hook = z_slot + hook_above_bottom                      # 상자 바닥이 홈 바닥일 때 아래 패드 높이





def motion_last_up():
    p_tcp, _ = world_pose(rcfg['tcp_prim'])
    return np.array(p_tcp) + np.array([0, 0, 0.12])


def ik_joints(pos, quat):
    """can_reach 와 같은 시드 탐색으로 관절해를 구하고, 현재 관절에 가장 가까운 해를 고른다."""
    import arm_motion as am
    quat = np.asarray(quat, float) / np.linalg.norm(quat)
    base = world_pose(motion.base)
    tool_quat = q_mul(quat, q_inv(motion.tcp_rotation))
    tool_pos = np.asarray(pos, float) - q_rot(tool_quat, motion.tcp_offset)
    motion.ik.set_robot_base_pose(*base)
    q_now = motion._positions(motion.arm)
    best = None
    for seed0 in (q_now, am._SIDE_REAR_SEED, am._SIDE_FRONT_SEED, am._REAR_TRAY_SEED):
        for w3 in (0.0, -90.0, 90.0, 180.0):
            sd = np.array(seed0, float).copy()
            if w3:
                sd[5] = np.deg2rad(w3)
            sol, ok = motion.ik.compute_inverse_kinematics('tool0', tool_pos, tool_quat, warm_start=sd,
                                                           position_tolerance=0.003, orientation_tolerance=0.03)
            if ok and motion._within_limits(motion.arm, sol):
                d = float(np.max(np.abs(np.asarray(sol) - q_now)))
                if best is None or d < best[0]:
                    best = (d, np.asarray(sol, float))
    return None if best is None else best[1]


def pose_at(P, ah, close_down=True):
    """아래 패드 중심 = P, 수평 접근 = ah 인 TCP (pos, quat)."""
    ah = np.asarray(ah, float)[:2] / np.linalg.norm(ah[:2])
    aw = np.array([ah[0] * math.cos(tilt), ah[1] * math.cos(tilt), math.sin(tilt)])
    q = hook_quat(aw, close_down)
    R = _quat_to_rotm(q)
    lo = pad_l if (R @ pad_l)[2] < (R @ pad_r)[2] else pad_r
    return np.asarray(P, float) - R @ lo, q


def rotz(v, ang):
    c, s_ = math.cos(ang), math.sin(ang)
    return np.array([c * v[0] - s_ * v[1], s_ * v[0] + c * v[1]])


ah0 = np.array(result['hook_plan']['approach_xy'])
P_lift = np.array([*result['cv']['bar_center_xy'], result['cv']['z_hook'] + args.lift]) + np.append(ah0 * in_d, 0)
z_slot = float(sp[2])
hook_above_bottom = result['cv']['z_hook'] - result['cv']['z_table']
if args.clamp:   # 닫힌 아래 패드 중심 ≈ 바 밑면 - 패드 반두께(0.008)
    hook_above_bottom = (result['cv']['z_bar_top'] - args.bar_thick - 0.008) - result['cv']['z_table']
P_slot = np.array([sp[0], sp[1], z_slot + hook_above_bottom]) + np.append(a2 * in_d, 0)
if args.occupied and args.occupied != slot_name:
    away = sp[:2] - np.array(world_pose(slots[args.occupied])[0][:2])
    away /= np.linalg.norm(away)
    P_slot[:2] += away * args.occ_bias
    log(f'이웃 {args.occupied} 반대쪽으로 놓기 목표 {args.occ_bias * 1000:.0f} mm 치우침')
z_carry = max(P_lift[2] + 0.10, P_slot[2] + args.carry_z)
ur = np.array(world_pose(f'{rprim}/ur_base_link')[0])
v0, v1 = P_lift[:2] - ur[:2], P_slot[:2] - ur[:2]
phi0, phi1 = math.atan2(v0[1], v0[0]), math.atan2(v1[1], v1[0])
dphi = (phi1 - phi0 + math.pi) % (2 * math.pi) - math.pi
r0, r1 = np.linalg.norm(v0), np.linalg.norm(v1)
wps = [('carry_up', np.array([P_lift[0], P_lift[1], z_carry]), ah0)]
ah_end = rotz(ah0, dphi)
dyaw = math.atan2(ah_end[0] * a2[1] - ah_end[1] * a2[0], float(np.dot(ah_end, a2)))
n = max(1, int(max(abs(math.degrees(dphi)), abs(math.degrees(dphi + dyaw))) // 10))
for k in range(1, n + 1):          # 공전과 손목 yaw 를 동시에 보간 (홈이 베이스에 가까워도 TCP 가 베이스에 붙지 않게)
    f = k / n
    ang = phi0 + dphi * f
    rr = r0 + (r1 - r0) * f
    wps.append((f'orbit{k}', np.array([ur[0] + rr * math.cos(ang), ur[1] + rr * math.sin(ang), z_carry]),
                rotz(ah0, (dphi + dyaw) * f)))
import robot_hardware as _rh
slot_depth = float(_rh.TRAY_LAYOUTS['gripper'][slot_name][4])          # 홈 깊이 (#52 설정 · 0.13 m)
above_dz = slot_depth + 0.05                                            # 블록 윗면 + 5 cm 에서 정렬 후 수직 하강
log(f'홈 깊이 {slot_depth:.3f} m → 정렬 높이 = 홈 바닥 + {above_dz:.3f} m')
wps += [('slot_above', P_slot + np.array([0, 0, above_dz]), a2), ('slot_down', P_slot + np.array([0, 0, 0.005 - lift_comp]), a2)]
log(f'홈 중심 {np.round(sp, 3).tolist()} · 홈 x축 {np.round(slot_x, 3).tolist()} · 걸기점 목표 {np.round(P_slot, 3).tolist()}')
log(f'운반 경유점 {len(wps)}개 · 공전 {math.degrees(dphi):.0f}° · 손목 {math.degrees(dyaw):.0f}° · 운반고 {z_carry:.3f}')
for name, P, ah in wps:
    pos, q = pose_at(P, ah)
    ok_ = run(name, lambda pos=pos, q=q: motion.goto(pos, q), 20 if name != 'slot_down' else 5)
    if not ok_ and name == 'slot_down' and args.search_mm > 0:
        # 막힘 = 목표 높이 미도달 (로봇 자신의 신호). 3 cm 올려 손가락축(a2)·바축 방향으로 옮겨 재시도
        d = args.search_mm / 1000.0
        ax_b = np.array([-a2[1], a2[0]])
        tries = [(+d, 0), (-d, 0), (0, +d), (0, -d), (+2 * d, 0), (-2 * d, 0), (0, +2 * d), (0, -2 * d)]
        for k, (da, db) in enumerate(tries, 1):
            off = np.append(a2 * da + ax_b * db, 0.0)
            run(f'search{k}_up', lambda pos=pos, q=q, off=off: motion.goto(pos + off + np.array([0, 0, 0.03]), q), 5)
            ok_ = run(f'search{k}_down', lambda pos=pos, q=q, off=off: motion.goto(pos + off, q), 5)
            if ok_:
                log(f'  넣기 탐색 {k}회째 성공 (손가락축 {da * 1000:+.0f} mm · 바축 {db * 1000:+.0f} mm)')
                result['insert_search'] = {'tries': k, 'a_mm': da * 1000, 'b_mm': db * 1000}
                break
        else:
            result['insert_search'] = {'tries': len(tries), 'ok': False}
    if not ok_ and name == 'slot_down':
        p_f, q_f, t_f = item_state()
        d = p_f - sp
        xb = _quat_to_rotm(q_f)[:2, 0]
        yb = (math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2])))) + 90) % 180 - 90
        log(f'  slot_down 막힘 시 홈 대비 yaw {yb:+.1f}°')
        log(f'  slot_down 막힘: 상자-홈 차이 앞뒤 {np.dot(d, slot_x):+.3f} 좌우 {np.dot(d, slot_y):+.3f} 높이 {d[2]:+.3f} 기울기 {t_f:.1f}°')
        result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f, 'blocked': True}
        snap('blocked_top', sp + np.array([0.02, 0.0, 1.3]), sp + np.array([0, 0, 0.2]))
        snap('blocked_rear', sp + np.append(-slot_x[:2] * 1.2, 0.55), sp + np.array([0, 0, 0.2]))
        snap('blocked_side', sp + np.append(-a2 * 1.2, 0.45), sp + np.array([0, 0, 0.2]))
        break
    if not ok_:
        p_f, _, t_f = item_state()
        result['stages'][name] = {'item': p_f.tolist(), 'tilt_deg': t_f}
        finish(f'{name}_failed')
    step(24 if name != 'slot_above' else 240)                # 홈 위에서 1 s 정지 → 흔들림 감쇠 후 하강
    p_c, q_c, t_c = item_state()
    xb = _quat_to_rotm(q_c)[:2, 0]
    yaw_s = math.degrees(math.atan2(xb[0] * slot_x[1] - xb[1] * slot_x[0], float(np.dot(xb, slot_x[:2]))))
    yaw_s = (yaw_s + 90) % 180 - 90                                  # 상자 앞뒤 대칭
    result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c, 'yaw_vs_slot_deg': yaw_s}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}° · 홈 대비 yaw {yaw_s:+.1f}°')
    if p_c[2] < P[2] - hook_above_bottom - 0.25:
        finish(f'dropped_during_{name}')
c_bar = sp[:2]
z_hook = P_slot[2]
a_h = a2
q2 = pose_at(P_slot, a2)[1]
a2_w = np.array([a2[0] * math.cos(tilt), a2[1] * math.cos(tilt), math.sin(tilt)])
step(120)
if args.clamp:
    run('unclamp', lambda: motion.gripper(False), 10)
    step(60)
z_hook = P_slot[2] - lift_comp
motion._gripping = False
p_rel, q_rel = world_pose(rcfg['tcp_prim'])
p_rel = np.array(p_rel, float)
q_rel = np.array(q_rel, float)
back = np.append(a2, 0.0)
released_ok = True
# 손끝 갈고리가 바 밑을 지나도록 내림 · 몸통 윗면에 닿으면(도달 못 함) 그 자리를 바닥으로 보고 5 mm 띄움
reached = run('unhook_down', lambda: motion.goto(p_rel + np.array([0, 0, -args.unhook_drop]), q_rel), 3)
p_now = np.array(world_pose(rcfg['tcp_prim'])[0], float)
if not reached:
    log(f'  unhook_down 접촉 정지: {p_rel[2] - p_now[2]:.3f} m 내려감 → 5 mm 띄워 후퇴')
p_low = p_now + np.array([0, 0, 0.005]) if not reached else p_now
result['unhook_drop_m'] = float(p_rel[2] - p_now[2])
for name, tgt, to in [
    ('unhook_settle', p_low, 5),
    ('retreat', p_low - 0.20 * back, 15),
    ('retreat_up', p_low - 0.20 * back + np.array([0, 0, 0.20]), 15),
]:
    if not run(name, lambda tgt=tgt: motion.goto(tgt, q_rel), to):
        result['stages'][name] = 'failed'
        released_ok = False
        break
    p_c, _, t_c = item_state()
    result['stages'][name] = {'item': p_c.tolist(), 'tilt_deg': t_c}
    log(f'  상자 {np.round(p_c, 3).tolist()} 기울기 {t_c:.1f}°')
step(240)

judge(released_ok)
