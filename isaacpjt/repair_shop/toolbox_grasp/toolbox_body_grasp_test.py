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
import subprocess
import os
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
ap.add_argument('--items', default=None, help='A+B 연속 시험: 예 toolbox_A,toolbox_B (waypoint-scan 전용)')
from shop_config import load_motion, location as _shop_location
_default_tray_pose = list(_shop_location('lift_1_tray'))
_default_orbit_spd = float((load_motion().get('arm') or {}).get('orbit_joint_speed_rad_s', 0.95))
_default_tb_w = str(Path.home() / 'Downloads/toolbox_AB_seg_v2_best.pt') if (Path.home() / 'Downloads/toolbox_AB_seg_v2_best.pt').exists() else str(Path.home() / '3rd_project_ws/data/models/toolbox_AB_seg_best.pt')
_default_rt_w = str(Path.home() / 'Downloads/retail_3cls_seg_v2_best.pt') if (Path.home() / 'Downloads/retail_3cls_seg_v2_best.pt').exists() else str(Path.home() / '3rd_project_ws/data/models/retail_3cls_seg_best.pt')

ap.add_argument('--current-scene', action='store_true', help='현재 GPU 장면의 실제 공구상자와 책상 배치 사용')
ap.add_argument('--waypoint-scan', action='store_true', help='임시 웨이포인트 스캔과 바퀴 주행을 포함한 시험')
ap.add_argument('--return-to-shelf', action='store_true',
                help='정리/반환 시험(PR #111): 작업자 트레이(Tray1)에 놓인 상자를 사선 AI 스캔 후 집어 책상 보관 위치로 반환')
ap.add_argument('--tray-base-pose', type=float, nargs=3, default=_default_tray_pose, metavar=('X', 'Y', 'YAW'))
ap.add_argument('--tray-standoff', type=float, default=0.85)
ap.add_argument('--desk-yaw', type=float, default=-math.pi / 2)
ap.add_argument('--desk-standoff', type=float, default=0.80)
ap.add_argument('--table-z', type=float, default=None)
ap.add_argument('--desk-z', type=float, default=0.45)
ap.add_argument('--scan-tilt-deg', type=float, default=45.0)
ap.add_argument('--recover-tries', type=int, default=2)
ap.add_argument('--regrasp-shift', type=float, default=0.08)
ap.add_argument('--regrasp-lift', type=float, default=0.05)
ap.add_argument('--reseat-tries', type=int, default=2)
ap.add_argument('--reseat-lift', type=float, default=0.03)
ap.add_argument('--inject-jam-mm', type=float, default=0.0)
ap.add_argument('--capture-front', action='store_true', help='정면 RGB-D와 카메라 변환만 저장')
ap.add_argument('--approach-goal', type=float, nargs=3, metavar=('X', 'Y', 'YAW'),
                help='정면 인식이 계산한 world 접근 목표만 단독 실행 (--current-scene --waypoint-scan 필요)')
ap.add_argument('--attempt-pick', action='store_true', help='정면 검출 이후 기존 상공 파지 시험도 시도')
ap.add_argument('--vision-python', default=os.environ.get('REPAIR_TOOLBOX_VISION_PYTHON') or str(Path.home() / '3rd_project_ws/envs/seg13/bin/python'))
ap.add_argument('--vision-weights', default=os.environ.get('REPAIR_TOOLBOX_WEIGHTS') or _default_tb_w)
ap.add_argument('--retail-weights', default=_default_rt_w)
ap.add_argument('--standoff', type=float, default=None, help='로봇 차체 중심 ↔ 상자 중심 앞뒤 거리 (m). 기본: 걸기 0.95 · 위에서 집기 0.80 (더 가까이 서서 팔꿈치가 위로 접히게)')
ap.add_argument('--lateral', type=float, default=0.0, help='상자가 로봇 기준 왼쪽(+)으로 치우친 양 (m)')
ap.add_argument('--hook-frac', type=float, default=0.40, help='구멍 높이 비율 (0=몸통 윗면, 1=바 윗면)')
ap.add_argument('--insert', type=float, default=0.035, help='패드 중심이 바 중심을 지나 더 들어갈 거리 (m)')
ap.add_argument('--tilt-deg', type=float, default=8.0, help='손끝을 위로 드는 각 (상자가 손끝으로 미끄러지지 않게)')
ap.add_argument('--carry-speed', type=float, default=_default_orbit_spd, help='공전(J1) 구간 관절 최대 속도 rad/s (motion.yaml 동기화)')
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
if args.current_scene and not (args.waypoint_scan and args.capture_front) and args.approach_goal is None:
    if not args.vision_weights or not Path(args.vision_weights).expanduser().is_file():
        ap.error('toolbox model missing: set --vision-weights or REPAIR_TOOLBOX_WEIGHTS')
    if not args.vision_python:
        ap.error('set --vision-python or REPAIR_TOOLBOX_VISION_PYTHON to a Python with ultralytics')
    args.vision_python = os.path.expanduser(args.vision_python)
    args.vision_weights = str(Path(args.vision_weights).expanduser().resolve())
    if not os.access(args.vision_python, os.X_OK):
        ap.error(f'vision Python is not executable: {args.vision_python}')
if (args.capture_front or args.approach_goal is not None) and (
        not args.current_scene or not args.waypoint_scan or args.items):
    ap.error('independent front/approach stage requires --current-scene --waypoint-scan and a single item')
if args.capture_front and args.approach_goal is not None:
    ap.error('select one independent stage')
if args.return_to_shelf:
    args.search_mm = 0.0
    args.reseat_tries = 0
    if not args.items:
        args.items = 'toolbox_A,toolbox_B'
    args.item = args.items.split(',')[0]
if args.body_grasp or args.current_scene or args.return_to_shelf:
    args.contact_log = True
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
cfg = load_config('pocket' if args.slot_clear is None else 'stable')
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
if not args.current_scene:
    for _v in cfg.values():
        if isinstance(_v, dict) and 'spawn_toolbox_slots' in _v:
            _v['spawn_toolbox_slots'] = False
store_xy = np.array(item_cfg['xy'], float)                      # 관제가 주는 '보관 위치'
desk_xy = None
if args.return_to_shelf:
    if args.waypoint_scan or args.current_scene:
        raise SystemExit('--return-to-shelf 는 --waypoint-scan / --current-scene 과 함께 쓸 수 없음')
    DESK_XY = {
        'toolbox_A': np.array(cfg['unified_env']['toolbox_table_items']['toolbox_A']['xy'], float),
        'toolbox_B': np.array(cfg['unified_env']['toolbox_table_items']['toolbox_B']['xy'], float),
    }
    _ty = float(args.tray_base_pose[2])
    _tf = np.array([math.cos(_ty), math.sin(_ty)])
    _tl = np.array([-_tf[1], _tf[0]])
    _tb = np.array(args.tray_base_pose[:2], float)
    TRAY_XY = {
        'toolbox_A': _tb + _tf * args.tray_standoff - _tl * 0.22,
        'toolbox_B': _tb + _tf * (args.tray_standoff + 0.16) + _tl * 0.22,
    }
    TRAY_CENTER = _tb + _tf * (args.tray_standoff + 0.08)
    desk_xy = DESK_XY[args.item]
    store_xy = TRAY_XY[args.item].copy()
    args.standoff = args.tray_standoff
    if args.table_z is None:
        args.table_z = 0.45
log(f'관제 보관 위치 {args.item}: xy={store_xy.tolist()}')
for v in cfg.values():
    if isinstance(v, dict) and ITEMS_KEY in v and args.item in v[ITEMS_KEY]:
        ti = v[ITEMS_KEY][args.item]
        ti['xy'] = [float(store_xy[0] + args.xy_noise[0]), float(store_xy[1] + args.xy_noise[1])]
        ti['yaw_deg'] = float(ti.get('yaw_deg', 0.0)) + args.yaw_noise_deg
yaw_r = float(args.tray_base_pose[2]) if args.return_to_shelf else -math.pi / 2
fwd = np.array([math.cos(yaw_r), math.sin(yaw_r)])
left = np.array([-fwd[1], fwd[0]])
base_xy = np.array(args.tray_base_pose[:2], float) if args.return_to_shelf else (store_xy - fwd * args.standoff - left * args.lateral)
if args.return_to_shelf:
    ITEM_CFGS = {}
    for v in cfg.values():
        if isinstance(v, dict):
            for _k in ('toolbox_table_items', 'tool_table_items'):
                for _nm, _c in (v.get(_k) or {}).items():
                    if _nm.startswith('toolbox_'):
                        ITEM_CFGS[_nm] = dict(_c)
    for v in cfg.values():
        if isinstance(v, dict) and 'toolbox_table_items' in v:
            v['tool_table_set'] = 'toolbox'
            v['spawn_toolbox_slots'] = False
            v['toolbox_table_items'] = {}
if args.waypoint_scan:
    if not args.current_scene:
        raise SystemExit('--waypoint-scan requires --current-scene')
    from shop_config import load_common, location
    profile = load_common('manipulation/observation_profiles.yaml')['profiles']['toolbox_front']
    x, y, yaw = location('toolbox_scan')
    wp = {'scan_waypoint': {'x': x, 'y': y, 'yaw': yaw},
          'approach_standoff_m': profile['approach_standoff_m'],
          'min_depth_pixels': profile['min_depth_pixels']}
    yaw_r = float(wp['scan_waypoint']['yaw'])
    fwd = np.array([math.cos(yaw_r), math.sin(yaw_r)])
    left = np.array([-fwd[1], fwd[0]])
    base_xy = np.array([wp['scan_waypoint']['x'], wp['scan_waypoint']['y']], float)
r1 = next(r for r in cfg['robots'] if r['name'] == 'robot1')
orig_spawn = list(r1['spawn'])                                # 장면 USD 안 robot1 위치 (clone_spawn 기준)
if args.current_scene or args.return_to_shelf:
    from shop_config import scene_path
    source = Usd.Stage.Open(str(scene_path(cfg)))
    source_matrix = UsdGeom.Xformable(source.GetPrimAtPath(r1['prim'])).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    pos = source_matrix.ExtractTranslation()
    direction = source_matrix.TransformDir(Gf.Vec3d(1, 0, 0))
    orig_spawn = [float(pos[0]), float(pos[1]), math.atan2(direction[1], direction[0])]
    log(f'USD 원본 robot1 배치: {orig_spawn}')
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
occ_prim = None
if args.return_to_shelf:
    args.occupied = None
    from unified_env import spawn_dynamic_item
    from shop_config import size_m as _size_m
    ITEM_PRIMS = {}
    _names = args.items.split(',') if args.items else [args.item]
    for _nm in _names:
        for _n in ('1', '2'):
            _orig = stage.GetPrimAtPath(f'/World/Toolboxes/ToolBox_{_nm[-1]}{_n}')
            if _orig.IsValid():
                _orig.SetActive(False)
        ITEM_PRIMS[_nm] = f'/World/items/tray_{_nm}'
        _icfg = ITEM_CFGS[_nm]
        _icfg['fallback_size'] = list(_size_m(_nm))
        _xy = TRAY_XY[_nm]
        _info = spawn_dynamic_item(stage, ITEM_PRIMS[_nm], str(asset_path(_nm)), (float(_xy[0]), float(_xy[1])),
                                   float(args.table_z), yaw_deg=math.degrees(float(args.tray_base_pose[2])) + 90.0,
                                   mass_kg=float(_icfg.get('mass_kg', 0.8)))
        log(f'상자 생성 {_nm}: {_info}')
    item_prim = ITEM_PRIMS[args.item]
    log(f'정리 시험: {_names} 를 Tray1 위에 올림 → 스캔(AI) 후 하나씩 책상 원위치로 반환 (책상 z {args.desk_z})')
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
        if args.return_to_shelf:
            contact_items = list(ITEM_PRIMS.values())
        elif args.waypoint_scan:
            contact_items = [cfg['items'][item]['prim'] for item in ('toolbox_A', 'toolbox_B')]
        else:
            contact_items = [item_prim]
        for p in contact_items:
            PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(resolve_rigid_body_path(p))).CreateThresholdAttr().Set(0.0)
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
                    CF['f'][key] = CF['f'].get(key, 0.0) + imp / max(1e-6, float(world.get_physics_dt() or PHYS_DT))
                    if imp > 0.0:                                   # 접촉점(월드) 평균 → 로그에서 홈 로컬로 변환
                        CF.setdefault('pt', {})[key] = np.mean([[float(v) for v in c.position] for c in cs], axis=0)
                    continue
                cs = data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                imp = sum(_sqrt(sum(float(v) ** 2 for v in c.impulse)) for c in cs)
                nm = ('L' if 'left' in other else 'R' if 'right' in other else other.split('/')[-1]) + ('pad' if 'finger_pad' in other else '')
                key = f'{nm}:{it.split("/")[-1]}'
                CF['f'][key] = CF['f'].get(key, 0.0) + imp / max(1e-6, float(world.get_physics_dt() or PHYS_DT))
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
if args.current_scene:
    # 기존 시험의 spawn_item과 동일하게 장면에 원래 있던 공구상자에도 물리 설정을 적용한다.
    from pxr import PhysxSchema
    material = UsdShade.Material.Define(stage, '/World/ToolboxTestGripMaterial')
    mat_api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    mat_api.CreateStaticFrictionAttr().Set(1.10)
    mat_api.CreateDynamicFrictionAttr().Set(1.05)
    physical_items = ([cfg['items'][item]['prim'] for item in ('toolbox_A', 'toolbox_B')]
                      if args.waypoint_scan else [item_prim])
    for item_path in physical_items:
        target = stage.GetPrimAtPath(resolve_rigid_body_path(item_path))
        phys = PhysxSchema.PhysxRigidBodyAPI.Apply(target)
        phys.CreateEnableCCDAttr().Set(True)
        phys.CreateLinearDampingAttr().Set(0.15)
        phys.CreateAngularDampingAttr().Set(0.25)
        for prim in Usd.PrimRange(stage.GetPrimAtPath(item_path)):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.strongerThanDescendants, 'physics')
    log('현재 장면 공구상자에 기존 시험 CCD·감쇠·마찰 재질 적용')
motion = SmoothArmMotion(world, rcfg, cfg)
motion.attach_physics(world)
if args.carry_scale != 1.0:
    for _a in ('carry_cart_speed', 'carry_joint_speed'):
        if hasattr(motion, _a):
            setattr(motion, _a, float(getattr(motion, _a)) * args.carry_scale)
    log(f'운반 속도 배율 {args.carry_scale}: cart {getattr(motion, "carry_cart_speed", None)} · joint {getattr(motion, "carry_joint_speed", None)}')
world.reset()

rb_item = resolve_rigid_body_path(item_prim)
PHYS_DT = float(world.get_physics_dt() or (1.0 / 60.0))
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
            _gui_every = max(1, int(round(0.033 / max(1e-4, PHYS_DT))))
            if _GUI_N[0] % _gui_every == 0:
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


if args.gui:                                                # 내 시점: 로봇·상자가 한눈에 보이는 위치에서 시작
    from isaacsim.core.utils.viewports import set_camera_view as _scv
    _t = [float(base_xy[0]), float(base_xy[1]) - 0.4, 0.8]
    _scv(eye=[_t[0] + 1.8, _t[1] + 2.3, 2.1], target=_t)
    world.render()
step(max(20, int(round(0.50 / PHYS_DT))), render=False)    # 안착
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
    if args.waypoint_scan:      # 로봇(웨이포인트)·책상·상자 열이 한 화면에 들어오도록
        _tg = np.array([base_xy[0], -7.0, 0.8])
        rec_init(_tg, _tg + np.array([3.9, 0.3, 1.8]))
    else:
        rec_init(_tg, _tg + np.array([2.9, -0.4, 1.5]))

result = {'item': args.item, 'slot': slot_name, 'args': vars(args), 'verdict': 'FAIL', 'reason': None,
          'gt_item_init': p0_item.tolist(), 'stages': {}}


class _TargetDone(BaseException):
    pass


class _PhaseDone(BaseException):
    pass


class _NothingToLoad(BaseException):
    pass


class _PlacementBad(BaseException):
    def __init__(self, reason):
        self.reason = reason


PHASE = 'load'
TARGETS = []      # 이번 실행에서 순서대로 집을 품목
TARGET_RESULTS = {}


def finish(reason=None):
    if reason is None and _iter + 1 < len(TARGETS):
        result['verdict'] = 'PASS'
        result['sim_time_s'] = round(sim_t[0], 3)
        TARGET_RESULTS[args.item] = json.loads(json.dumps({k: v for k, v in result.items() if k != 'args'}, default=float))
        log(f'대상 {args.item} 완료 → 다음 대상으로')
        raise _TargetDone()
    result['reason'] = reason
    if TARGET_RESULTS:
        result['targets'] = TARGET_RESULTS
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



def run_approach(goal):
    from contextlib import closing
    from toolbox_grasp.mecanum_approach import approach_frames

    with closing(approach_frames(motion, f'{rprim}/base_link', goal, lambda: sim_t[0])) as drive:
        while True:
            try:
                next(drive)
            except StopIteration as done:
                arrived, dist, dyaw = done.value
                break
            step()
    log(f'접근 주행: arrived={arrived} 거리오차={dist:.3f} m yaw오차={math.degrees(dyaw):.1f}°')
    if not arrived:
        finish('approach_drive_timeout')


if args.approach_goal is not None:
    _iter = 0
    if not run('drive_home', lambda: motion.goto_joints(np.deg2rad([0, -95, 130, 55, 90, 0])), 20):
        finish('drive_home_failed')
    result['approach_goal'] = args.approach_goal
    run_approach(args.approach_goal)
    finish()


def teleport_base(goal_xy, goal_yaw, carry_rbs=None):
    bp, bq = world_pose(f'{rprim}/base_link')
    Rb = _quat_to_rotm(bq)
    dth = goal_yaw - math.atan2(Rb[1, 0], Rb[0, 0])
    cs_, sn_ = math.cos(dth), math.sin(dth)
    rot_xy = lambda v: np.array([cs_ * v[0] - sn_ * v[1], sn_ * v[0] + cs_ * v[1]])  # noqa: E731
    rp_, ro_ = motion.robot.get_world_poses()
    rp_ = np.asarray(rp_.numpy() if hasattr(rp_, 'numpy') else rp_, float).reshape(-1, 3)[0]
    ro_ = np.asarray(ro_.numpy() if hasattr(ro_, 'numpy') else ro_, float).reshape(-1, 4)[0]
    new_xy = np.asarray(goal_xy, float) + rot_xy(rp_[:2] - np.asarray(bp[:2]))
    yaw_root = 2 * math.atan2(ro_[3], ro_[0]) + dth
    q_dz = np.array([math.cos(dth / 2), 0.0, 0.0, math.sin(dth / 2)])
    moved = []
    for rb_ in (carry_rbs or []):
        p0_, q0_ = world_pose(rb_)
        moved.append((rb_, np.append(np.asarray(goal_xy, float) + rot_xy(np.asarray(p0_[:2]) - np.asarray(bp[:2])), p0_[2]),
                      q_mul(q_dz, np.asarray(q0_, float))))
    q_dof_ = np.asarray(motion.robot.get_dof_positions(), float).reshape(1, -1)
    motion.robot.set_world_poses(positions=np.array([[new_xy[0], new_xy[1], rp_[2]]]),
                                 orientations=np.array([[math.cos(yaw_root / 2), 0.0, 0.0, math.sin(yaw_root / 2)]]))
    motion.robot.set_dof_positions(q_dof_)
    motion.robot.set_dof_position_targets(q_dof_)
    motion.robot.set_dof_velocities(np.zeros((1, len(list(motion.robot.dof_names)))))
    if moved:
        from arm_link import set_world_pose as _swp
        for rb_, p1_, q1_ in moved:
            _swp(rb_, p1_, q1_)
    motion.reset_interpolation()
    return [m[1] for m in moved]


def drive_base(goal_xy, goal_yaw):
    from toolbox_grasp.desk_drive import MecanumDeskDrive

    def base_pose_():
        bp_, bq_ = world_pose(f'{rprim}/base_link')
        R_ = _quat_to_rotm(bq_)
        return np.asarray(bp_[:2], float), math.atan2(R_[1, 0], R_[0, 0])

    drv = MecanumDeskDrive(motion.robot, base_pose_, goal_xy, goal_yaw)
    while True:
        r_ = drv.step(sim_t[0])
        if r_ != 'running':
            break
        step()
    step(max(6, int(round(0.25 / PHYS_DT))))
    log(f'  메카넘 구동 이동: {r_} · 남은 거리 {drv.dist:.3f} m · yaw 오차 {math.degrees(drv.dyaw):.1f}°')
    return r_ == 'done'


def stow_before_move(item):
    qr_ = SLOT_READY_Q.get(item)
    if qr_ is None:
        return
    q_now_ = np.array(motion._positions(motion.arm), float)
    dj1_ = abs((q_now_[0] - qr_[0] + math.pi) % (2 * math.pi) - math.pi)
    if dj1_ <= math.radians(60):
        return
    motion.gripper(False)
    if not run('stow_fold', lambda: motion.goto_joints(np.deg2rad([0, -95, 130, 55, 90, 0])), 25):
        _finish_real('stow_fold_failed')
    if not run('stow_ready', lambda: motion.goto_joints(qr_), 25):
        _finish_real('stow_ready_failed')


# ── 대상별 순차 실행 (같은 시뮬 안에서 A → 평행이동 → B) ─────────────────
TARGETS[:] = args.items.split(',') if args.items else [args.item]
_seq_path = HERE / 'toolbox_grasp_sequence.py'
_seq_text = _seq_path.read_text()
_seq_code = compile('\n' * 667 + _seq_text, str(_seq_path), 'exec')
if args.return_to_shelf:
    _marker = '# ── 5) 판정'
    _head, _tail = _seq_text.split(_marker, 1)
    _pre_path = HERE / 'toolbox_unload_prelude.py'
    _unload_code = compile(_pre_path.read_text() + '\n' + '\n' * _head.count('\n') + _marker + _tail, str(_seq_path), 'exec')
    _finish_real = finish

    def finish(reason=None, _real=_finish_real):
        if reason is None:
            raise _PhaseDone()
        _real(reason)

    PENDING = list(TARGETS)
    LOADED = []
    LOADED_REMAINING = []
    SLOT_READY_Q = {}
    PER_ITEM = {}
    LOAD_IDX = 0
    _iter = 0
    while PENDING:
        PHASE = 'load'
        args.elbow_up = True
        result['stages'] = {}
        result['verdict'] = 'FAIL'
        result['reason'] = None
        try:
            exec(_seq_code, globals())
        except _NothingToLoad:
            log('  스캔 결과 더 실을 수 있는 품목 없음 → 적재 종료')
            break
        except _PhaseDone:
            pass
        LOADED.append(args.item)
        LOADED_REMAINING.append(args.item)
        SLOT_READY_Q[args.item] = np.array(motion._positions(motion.arm), float).copy()
        PENDING.remove(args.item)
        PER_ITEM[args.item] = {'load': json.loads(json.dumps({k: v for k, v in result.items() if k in ('final', 'stages')}, default=float))}
        LOAD_IDX += 1
        log(f'── 적재 완료: {args.item} (실린 것 {LOADED}, 남은 후보 {PENDING}) ──')
    if not LOADED:
        _finish_real('scan_target_not_detected')
    log(f'── 적재 종료 {LOADED} → 한 번에 책상 앞으로 운송 후 하역 ──')
    for _idx, _it in enumerate(list(LOADED)):
        if _idx > 0:
            stow_before_move(_it)
        UNLOAD_IDX = _idx
        args.item = _it
        slot_name = _it
        item_prim = ITEM_PRIMS[_it]
        rb_item = resolve_rigid_body_path(item_prim)
        item_cfg = ITEM_CFGS[_it]
        result['item'] = _it
        result['slot'] = slot_name
        result['stages'] = {}
        result['verdict'] = 'FAIL'
        result['reason'] = None
        PHASE = 'unload'
        if args.gui:
            from isaacsim.core.utils.viewports import set_camera_view as _scv2
            _dt = DESK_XY[_it]
            _scv2(eye=[float(_dt[0]) + 1.8, float(_dt[1]) + 2.5, 2.0], target=[float(_dt[0]), float(_dt[1]), 0.65])
        try:
            exec(_unload_code, globals())
        except _PhaseDone:
            pass
        LOADED_REMAINING.remove(_it)
        PER_ITEM[_it]['unload'] = json.loads(json.dumps({k: v for k, v in result.items() if k in ('final', 'stages')}, default=float))
        log(f'── 하역 완료: {_it} ──')
    finish = _finish_real
    result['loaded_order'] = LOADED
    result['per_item'] = PER_ITEM
    TARGETS[:] = [LOADED[0]]
    _iter = 0
    finish(None)
    sys.exit(0)

for _iter, _it in enumerate(TARGETS):
    args.item = _it
    if not args.slot or _iter:
        slot_name = _it
    result['item'] = _it
    result['slot'] = slot_name
    result['stages'] = {}
    result['verdict'] = 'FAIL'
    result['reason'] = None
    try:
        exec(_seq_code, globals())
    except _TargetDone:
        continue
