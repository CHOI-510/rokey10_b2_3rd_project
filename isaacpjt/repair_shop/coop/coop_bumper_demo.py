"""두 대의 Ridgeback + UR10e + Robotiq 2F-140 + 손목 D455 협동 범퍼 인지·파지·주행 운반·거치대 안착 (Isaac Sim 5.1).

흐름 (6단계):
  0. CAD 품목 메타데이터(coop_items.yaml, required_robots=2) 확인 및 런타임 하드웨어 조립
     (원본 팀 USD 무수정: UR10e 받침대 라이저 +0.25m · 공용 테이퍼 고무패드 2->5mm · mimic 강성/감쇠 보강)
  1. 스캔 동반 접근(1A) -> 손목 D455 RGB-D + CPU 전용 YOLO26s-seg 추론(VRAM 0 MiB) + 3D 복셀 Trimmed ICP 정합(2)
     -> 인식된 범퍼 실측 위치·회전에 맞춘 적응형 측면 정차 슬롯 동반 진입(1B)
  2. 양팔 최적 파지 축 계산(3): 후방 개방 날개 평탄 수직벽 Antipodal · CoM 균형 · UR10e 도달 여유 · D455 하향 무충돌 자세 산출
  3. 순차 물리 마찰 파지 & 폐쇄 사슬 수직 들기(4): attach/D6/teleport 없이 4-패드 실제 고무 마찰 파지 + 정적 예압 잠금 후 +18cm 부양
  4. 폐쇄 사슬 + Leader-Follower 대형 주행·회전 운반(5): 실시간 6-DoF 베이스 기울기 보상 + 수평 비등방성 어드미턴스로 수령 거치대 상공 진입
  5. 수령 거치대 안착 및 퇴각(6): 광폭 고무 안장 H-프레임 수령 거치대(z=0.25m)에 수직 하강 · 개방 · 후방 직선 이탈 · 팔 접기 · 베이스 후진 퇴각
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import shutil
import signal
import sys
import tempfile
import time
import traceback
from contextlib import ExitStack
from pathlib import Path

COOP_DIR = Path(__file__).resolve().parent
REPAIR_SHOP_DIR = COOP_DIR.parent
PERC_DIR = REPAIR_SHOP_DIR / 'perception'
REPO_ROOT = REPAIR_SHOP_DIR.parents[1]
_REPO_ASSETS_DIR = REPO_ROOT / 'repair_equipment' / 'asset'


def _default_assets_dir() -> str:
    env_dir = os.environ.get('COBOT3_SEG13_ASSET')
    if env_dir:
        return os.path.expanduser(env_dir)
    if (_REPO_ASSETS_DIR / 'Front_Bumper.usd').is_file():
        return str(_REPO_ASSETS_DIR)
    return os.path.expanduser('~/3rd_project_ws/data/seg13/src/asset')


ap = argparse.ArgumentParser(allow_abbrev=False, description='Dual-robot cooperative bumper approach, Seg, grasp, transport, and place')
ap.add_argument('--usd', default=os.environ.get(
    'COBOT3_FRONT_ARM_USD',
    os.path.expanduser('~/rokey_moveit_ws/src/front_arm_isaac/usd/environment_setting_robot1_nav_05_front_arm.usd'),
))
ap.add_argument('--assets', default=_default_assets_dir())
ap.add_argument('--out', default='/tmp/coop_bumper_run')
ap.add_argument('--headless', action='store_true')
ap.add_argument('--mode', choices=['pick_transport_place', 'pick_lift'], default='pick_transport_place',
                help='pick_transport_place = 인지·파지·폐쇄사슬 주행운반·수령거치대 안착(기본) · pick_lift = 제자리 들기·유지')
ap.add_argument('--pose-source', choices=['seg', 'gt'], default='seg',
                help='seg = D455 + YOLO26s-seg 인식 기반 자세 추정(기본) · gt = 시뮬 정답 대조군')
ap.add_argument('--grasp-mode', choices=['friction', 'd6'], default='friction',
                help='friction = 실제 고무 패드 마찰 파지(기본) · d6 = 조인트 근사 대조군')
ap.add_argument('--base-comp', choices=['on', 'off'], default='on',
                help='주행·회전 중 실시간 6-DoF 베이스 자세(기울기/바운스) IK 보상 활성화(기본 on)')
ap.add_argument('--follower-mode', choices=['admittance', 'rigid'], default='admittance',
                help='Follower 폐쇄 사슬 모드: admittance(수평 순응 + Z 고강성, 기본) · rigid')
ap.add_argument('--lift-height', type=float, default=0.18,
                help='TCP 수직 상승 명령량(m, 기본 0.18m -> 실제 8kg 범퍼 CoM +17.5cm 부양)')
ap.add_argument('--hold-seconds', type=float, default=1.8)
ap.add_argument('--stand-height', type=float, default=0.25)
ap.add_argument('--station-xy', type=float, nargs=2, default=[-14.20, -5.33], metavar=('X', 'Y'),
                help='픽업 범퍼 거치소 중심 월드 XY(m)')
ap.add_argument('--station-yaw-deg', type=float, default=90.0,
                help='로봇이 픽업 거치소를 바라보는 진입 방위각(deg)')
ap.add_argument('--place-xy', type=float, nargs=2, default=None, metavar=('X', 'Y'),
                help='전달(수령) 거치대 중심 월드 XY(m, 미지정 시 coop_items.yaml 기본값 사용)')
ap.add_argument('--place-yaw-deg', type=float, default=None,
                help='로봇이 전달(수령) 거치대를 바라보는 진입 방위각(deg, 미지정 시 coop_items.yaml 기본값 사용)')
ap.add_argument('--corridor-waypoint', action='append', type=float, nargs=3,
                metavar=('X_M', 'Y_M', 'YAW_DEG'),
                help='Repeat for a prevalidated formation corridor (isolated demo only)')
ap.add_argument('--arm-raise', type=float, default=0.25,
                help='[단일 로봇 하드웨어 · PR #35 호환] UR10e 받침대 라이저 상향 높이(m, 기본 0.25m, 팀 USD 미변경)')
ap.add_argument('--pad-cap', choices=['taper', 'flat', 'none'], default='taper',
                help='[단일 로봇 하드웨어 · PR #35 호환] 2F-140 공용 테이퍼 고무패드 부착(기본 taper: 2->5mm)')
ap.add_argument('--cap-layer', type=float, default=0.002)
ap.add_argument('--cap-taper', type=float, default=0.003)
ap.add_argument('--mimic-freq', type=float, default=25000.0,
                help='2F-140 4절 링크 손끝 mimic 강성 주파수(기본 25000)')
ap.add_argument('--mimic-damping', type=float, default=0.7,
                help='2F-140 4절 링크 손끝 mimic 감쇠비(기본 0.7)')
ap.add_argument('--pad-compliant-k', type=float, default=0.0,
                help='고무 패드 유연 접촉 강성 N/m (기본 0.0 = PR #35 기본 강체 비틀림 패치 마찰 100% 활성)')
ap.add_argument('--pad-compliant-d', type=float, default=0.0,
                help='고무 패드 유연 접촉 감쇠 N·s/m')
ap.add_argument('--finger-max-force', type=float, default=55.0,
                help='2F-140 주 관절 최대 토크(N·m)')
ap.add_argument('--finger-stiffness', type=float, default=1500.0,
                help='2F-140 구동 강성(안착 정지각 + 예압 상한 잠금으로 고마찰 피칭 억제 및 수박씨 이탈 동시 방지)')
ap.add_argument('--finger-damping', type=float, default=12.0)
ap.add_argument('--grip-preload-rad', type=float, default=0.032,
                help='양쪽 패드 안착 정지각(stall) 대비 정적 탄성 예압 각도(rad, 기본 0.032rad -> ~48 N·m 균일 파지 토크)')
ap.add_argument('--pad-mu', type=float, default=3.00)
ap.add_argument('--bumper-offset-x', type=float, default=0.0, help='거치소 좌표계 좌우(u) 범퍼 배치 오차(m)')
ap.add_argument('--bumper-offset-y', type=float, default=0.0, help='거치소 좌표계 전후(v) 범퍼 배치 오차(m)')
ap.add_argument('--bumper-offset-yaw-deg', type=float, default=0.0, help='거치대 위 범퍼 초기 Yaw 회전 오차(deg)')
ap.add_argument('--gui-hold-seconds', type=float, default=0.0,
                help='GUI 모드(PG_GUI=1) 완료 후 화면 확인 대기 시간(s)')
ap.add_argument('--record', action='store_true', help='외부 다각도 PNG/GIF 녹화 활성화 (기본 OFF = 고속 물리 검증)')
ap.add_argument('--final-approach-seconds', type=float, default=16.0,
                help='최종 파지 슬롯 접근의 시뮬레이션 제한(s, 0은 실패 경로 확인용)')
ap.add_argument('--timeout', type=float, default=320.0, help='최대 시뮬레이션 wall-clock 제한(s)')

for p in (str(COOP_DIR), str(REPAIR_SHOP_DIR), str(PERC_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)


def initialize_simulation():
    global simulation_app, np, omni, rep, yaml, Image, ImageDraw
    global Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
    global World, Articulation, LulaKinematicsSolver, interface_config_loader
    global clone_spawn, physics_collision, q_inv, q_mul, q_rot, world_pose
    global compute_adaptive_flank_goals, compute_optimal_dual_grasp, compute_optimal_wing_grasp
    global load_cad_bumper_vertices, register_cad_to_seg_points, rotm_to_quat_wxyz
    global AdmittanceConfig, FormationTransportController, LeaderFollowerCoordinator
    global MecanumFormationDriver, RIDGEBACK_WHEEL_NAMES, min_jerk, wrap_angle
    global robot_hardware, seg_bridge
    global _TRAVEL_Q, _HIGH_OUT_L, _HIGH_OUT_F, _GRASP_SEED_Q, _GRASP_SEED_RAISED_Q

    import seg_bridge

    seg_bridge.validate_model_paths()

    from isaacsim import SimulationApp  # noqa: E402

    simulation_app = SimulationApp({
        'headless': args.headless,
        'fast_shutdown': False,
        'width': 1280,
        'height': 720,
        'extra_args': [
            '--/app/useFabricSceneDelegate=false',
        ],
    })

    import numpy as np  # noqa: E402
    import omni.kit.app  # noqa: E402
    import omni.replicator.core as rep  # noqa: E402
    import omni.usd  # noqa: E402
    import yaml  # noqa: E402
    from PIL import Image, ImageDraw  # noqa: E402
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
    from isaacsim.core.api import World  # noqa: E402
    from isaacsim.core.experimental.prims import Articulation  # noqa: E402
    from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver, interface_config_loader  # noqa: E402

    import clone_spawn  # noqa: E402
    import physics_collision  # noqa: E402
    from arm_link import q_inv, q_mul, q_rot, world_pose  # noqa: E402
    from dual_grasp_planner import (  # noqa: E402
        compute_adaptive_flank_goals,
        compute_optimal_dual_grasp,
        compute_optimal_wing_grasp,
        load_cad_bumper_vertices,
        register_cad_to_seg_points,
        rotm_to_quat_wxyz,
    )
    from leader_follower_ctrl import (  # noqa: E402
        AdmittanceConfig,
        FormationTransportController,
        LeaderFollowerCoordinator,
        MecanumFormationDriver,
        RIDGEBACK_WHEEL_NAMES,
        min_jerk,
        wrap_angle,
    )
    import robot_hardware  # noqa: E402

    _TRAVEL_Q = np.deg2rad([0.0, -125.0, 125.0, 90.0, 90.0, 0.0])         # 주행용 안전 접힘 자세
    _HIGH_OUT_L = np.deg2rad([35.0, -100.0, 50.0, -40.0, -90.0, 0.0])     # Leader 바깥쪽 상공 완전 회피 자세
    _HIGH_OUT_F = np.deg2rad([-35.0, -100.0, 50.0, -40.0, -90.0, 0.0])    # Follower 바깥쪽 상공 완전 회피 자세
    _GRASP_SEED_Q = np.deg2rad([0.0, -70.0, 95.0, -115.0, -90.0, 0.0])
    _GRASP_SEED_RAISED_Q = np.deg2rad([0.0, -52.0, 98.0, -135.0, -90.0, 0.0])

t_wall_start = time.monotonic()


def log(msg: str):
    print(f'[coop {time.monotonic() - t_wall_start:6.2f}s] {msg}', flush=True)


def quat_to_rotm(q) -> np.ndarray:
    w, x, y, z = [float(v) for v in q]
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def yaw_from_quat(q) -> float:
    R = quat_to_rotm(q)
    return float(math.atan2(R[1, 0], R[0, 0]))


def roll_pitch_deg(q) -> tuple:
    R = quat_to_rotm(q)
    pitch = math.degrees(math.asin(float(np.clip(-R[2, 0], -1.0, 1.0))))
    roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    return roll, pitch


OFFICIAL_ARM_DRIVES = {
    'ur_shoulder_pan_joint': (17226.220703125, 0.5742073655128479, 330.0),
    'ur_shoulder_lift_joint': (21281.20703125, 0.7093734741210938, 330.0),
    'ur_elbow_joint': (182618.796875, 6.0872931480407715, 150.0),
    'ur_wrist_1_joint': (182618.796875, 6.0872931480407715, 56.0),
    'ur_wrist_2_joint': (4802.0947265625, 0.16006982326507568, 56.0),
    'ur_wrist_3_joint': (238.061279296875, 0.007935375906527042, 56.0),
}



def prepare_dual_robot_stage(src_usd: str, leader_spawn: list, follower_spawn: list) -> str:
    """원본 front_arm.usd를 건드리지 않고 임시 폴더에 복사해 robot2 복제 및 위치 배치를 수행한다."""
    tmp_dir = tempfile.mkdtemp(prefix='coop_stage_')
    copied = os.path.join(tmp_dir, os.path.basename(src_usd))
    shutil.copyfile(src_usd, copied)

    # robot1 원본 위치는 [-15.5, -7.7, pi/2] -> leader_spawn으로 이동, follower_spawn으로 복제
    cfg = {
        'robots': [
            {
                'name': 'robot1',
                'prim': '/World/robot1',
                'graph': '/World/Robot1ROS2',
                'spawn': [-15.5, -7.7, math.pi / 2.0],
                'tcp_prim': '/World/robot1/gripper_center',
            },
            {
                'name': 'robot2',
                'clone_from': 'robot1',
                'spawn': follower_spawn,
            },
        ],
    }
    spawned = clone_spawn.build_spawn_scene(copied, cfg)

    # Leader(robot1)도 leader_spawn으로 평행이동 & 단독 실행이므로 ROS2 그래프 제거(바퀴 충돌 방지)
    layer = Sdf.Layer.FindOrOpen(spawned)
    stage = Usd.Stage.Open(layer, load=Usd.Stage.LoadNone)
    stage.SetEditTarget(Usd.EditTarget(layer))

    r1 = stage.GetPrimAtPath('/World/robot1')
    local1 = UsdGeom.Xformable(r1).GetLocalTransformation()
    delta1 = (
        clone_spawn._spawn_matrix([-15.5, -7.7, math.pi / 2.0]).GetInverse()
        * clone_spawn._spawn_matrix(leader_spawn)
    )
    UsdGeom.Xformable(r1).MakeMatrixXform().Set(local1 * delta1)

    # ROS2 OmniGraph 제거 (standalone 바퀴 velocity 제어와 충돌 방지 · 프로토타입/인스턴싱 원형 보존!)
    edit = Sdf.BatchNamespaceEdit()
    for gp in ('/World/Robot1ROS2', '/World/Robot2ROS2'):
        if layer.GetPrimAtPath(gp):
            edit.Add(Sdf.Path(gp), Sdf.Path.emptyPath)
    layer.Apply(edit)
    layer.Save()

    log(f'2대 로봇 임시 스테이지 생성: {spawned} (Leader={leader_spawn}, Follower={follower_spawn})')
    return spawned


def rebind_sonata_materials(stage, asset_prim, fpath: str, sonata_usda: str) -> int:
    """Front_Bumper.usd의 재질을 Sonata_Maintenance_V5.usda /Sonata/Looks로 재바인딩한다."""
    if not os.path.isfile(sonata_usda):
        return 0
    if not stage.GetPrimAtPath('/World/SonataLooks').IsValid():
        looks = stage.DefinePrim('/World/SonataLooks')
        looks.GetReferences().AddReference(sonata_usda, '/Sonata/Looks')
    prefix = '/World/Sonata_Maintenance_V5/Looks/'
    layer = Sdf.Layer.FindOrOpen(fpath)
    dp = '/' + layer.defaultPrim if layer.defaultPrim else ''
    count = 0

    def visit(path):
        nonlocal count
        if path.IsPropertyPath() and path.name == 'material:binding':
            for t in layer.GetRelationshipAtPath(path).targetPathList.GetAddedOrExplicitItems():
                ts = str(t)
                if ts.startswith(prefix):
                    rel = str(path.GetPrimPath())[len(dp):]
                    prim = stage.GetPrimAtPath(asset_prim.GetPath().pathString + rel)
                    mat = UsdShade.Material(stage.GetPrimAtPath('/World/SonataLooks/' + ts[len(prefix):]))
                    if prim and mat:
                        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
                        count += 1

    layer.Traverse(Sdf.Path('/'), visit)
    return count


def add_static_box(stage, path: str, center, size, yaw_rad: float = 0.0, color=(0.20, 0.23, 0.28), mu=0.9):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center]))
    if abs(yaw_rad) > 1e-6:
        xf.AddRotateZOp().Set(math.degrees(yaw_rad))
    xf.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in size]))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    mat_path = '/World/items/fixture_bumper_stand/stand_mat'
    if not stage.GetPrimAtPath(mat_path).IsValid():
        mat = UsdShade.Material.Define(stage, mat_path)
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr().Set(mu)
        pm.CreateDynamicFrictionAttr().Set(0.8 * mu)
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
        UsdShade.Material(stage.GetPrimAtPath(mat_path)),
        UsdShade.Tokens.strongerThanDescendants,
        'physics',
    )
    return cube


def build_dual_post_stand(stage, stand_xy, stand_z: float, post_spacing: float = 0.76,
                          post_w: float = 0.08, saddle_depth: float = 0.36, lip_h: float = 0.022,
                          station_yaw_rad: float = math.pi / 2.0):
    """임의 방위각(station_yaw_rad)을 지원하는 z=0.25m H-프레임 2점 받침 범퍼 거치대."""
    center_xy = np.asarray(stand_xy, dtype=float)[:2]
    v_st = np.array([math.cos(station_yaw_rad), math.sin(station_yaw_rad)], dtype=float)
    u_st = np.array([math.sin(station_yaw_rad), -math.cos(station_yaw_rad)], dtype=float)
    rot_yaw = station_yaw_rad - math.pi / 2.0

    UsdGeom.Xform.Define(stage, '/World/items')
    UsdGeom.Xform.Define(stage, '/World/items/fixture_bumper_stand')

    add_static_box(stage, '/World/items/fixture_bumper_stand/base_crossbar',
                   (center_xy[0], center_xy[1], 0.01), (post_spacing + 0.14, 0.06, 0.02), yaw_rad=rot_yaw)
    for side, su in (('L', -post_spacing / 2.0), ('R', post_spacing / 2.0)):
        p_post = center_xy + su * u_st
        add_static_box(stage, f'/World/items/fixture_bumper_stand/foot_{side}',
                       (p_post[0], p_post[1], 0.01), (0.08, 0.42, 0.02), yaw_rad=rot_yaw)
        col_h = max(0.05, stand_z - 0.035)
        add_static_box(stage, f'/World/items/fixture_bumper_stand/post_{side}',
                       (p_post[0], p_post[1], 0.02 + col_h / 2.0), (post_w, 0.08, col_h), yaw_rad=rot_yaw)
        add_static_box(stage, f'/World/items/fixture_bumper_stand/saddle_{side}',
                       (p_post[0], p_post[1], stand_z - 0.0075),
                       (post_w + 0.04, saddle_depth, 0.015), yaw_rad=rot_yaw, color=(0.12, 0.14, 0.18))
        for tag, dv in (('front', -saddle_depth / 2.0 + 0.01), ('back', saddle_depth / 2.0 - 0.01)):
            p_lip = p_post + dv * v_st
            add_static_box(stage, f'/World/items/fixture_bumper_stand/lip_{side}_{tag}',
                           (p_lip[0], p_lip[1], stand_z + lip_h / 2.0),
                           (post_w + 0.04, 0.02, lip_h), yaw_rad=rot_yaw, color=(0.75, 0.22, 0.18))
        p_br = p_post + (saddle_depth / 2.0 - 0.01) * v_st
        add_static_box(stage, f'/World/items/fixture_bumper_stand/backrest_{side}',
                       (p_br[0], p_br[1], stand_z + 0.06),
                       (0.05, 0.02, 0.12), yaw_rad=rot_yaw, color=(0.30, 0.34, 0.40))


def build_receiving_bumper_stand(
    stage,
    stand_xy,
    stand_z: float,
    post_spacing: float = 0.76,
    post_w: float = 0.08,
    saddle_w: float = 0.20,
    saddle_depth: float = 0.62,
    lip_h: float = 0.016,
    station_yaw_rad: float = math.pi / 2.0,
):
    """정비구역 전달(수령)용 광폭 고무 안장 H-프레임 범퍼 거치대(/World/items/fixture_place_stand).

    픽업 거치대와 동일한 높이(z=0.25m)와 기둥 간격(0.76m)을 유지해 추후 재파지와 호환되면서도,
    수직 하강 및 후방 날개 수평 퇴각 시 걸림이 없도록 수직 등받이 기둥 없이 광폭 고무 안장(0.20x0.62m)과
    저상 외곽 스토퍼 림(16mm)으로 하중을 안정 지지한다.
    """
    center_xy = np.asarray(stand_xy, dtype=float)[:2]
    v_st = np.array([math.cos(station_yaw_rad), math.sin(station_yaw_rad)], dtype=float)
    u_st = np.array([math.sin(station_yaw_rad), -math.cos(station_yaw_rad)], dtype=float)
    rot_yaw = station_yaw_rad - math.pi / 2.0

    UsdGeom.Xform.Define(stage, '/World/items')
    UsdGeom.Xform.Define(stage, '/World/items/fixture_place_stand')

    add_static_box(stage, '/World/items/fixture_place_stand/base_crossbar',
                   (center_xy[0], center_xy[1], 0.01), (post_spacing + 0.18, 0.07, 0.02),
                   yaw_rad=rot_yaw, color=(0.18, 0.28, 0.34), mu=1.05)
    for side, su in (('L', -post_spacing / 2.0), ('R', post_spacing / 2.0)):
        p_post = center_xy + su * u_st
        add_static_box(stage, f'/World/items/fixture_place_stand/foot_{side}',
                       (p_post[0], p_post[1], 0.01), (0.10, 0.54, 0.02),
                       yaw_rad=rot_yaw, color=(0.18, 0.28, 0.34), mu=1.05)
        col_h = max(0.05, stand_z - 0.035)
        add_static_box(stage, f'/World/items/fixture_place_stand/post_{side}',
                       (p_post[0], p_post[1], 0.02 + col_h / 2.0), (post_w, 0.10, col_h),
                       yaw_rad=rot_yaw, color=(0.20, 0.32, 0.38), mu=1.05)
        add_static_box(stage, f'/World/items/fixture_place_stand/saddle_{side}',
                       (p_post[0], p_post[1], stand_z - 0.0075),
                       (saddle_w, saddle_depth, 0.015),
                       yaw_rad=rot_yaw, color=(0.12, 0.42, 0.46), mu=1.10)
        for tag, dv in (('front', -saddle_depth / 2.0 + 0.012), ('back', saddle_depth / 2.0 - 0.012)):
            p_lip = p_post + dv * v_st
            add_static_box(stage, f'/World/items/fixture_place_stand/lip_{side}_{tag}',
                           (p_lip[0], p_lip[1], stand_z + lip_h / 2.0),
                           (saddle_w, 0.024, lip_h),
                           yaw_rad=rot_yaw, color=(0.88, 0.56, 0.14), mu=1.10)


def spawn_front_bumper(stage, bumper_xy, stand_z: float, assets_dir: str, required_robots: int = 2,
                       station_yaw_deg: float = 90.0, yaw_offset_deg: float = 0.0) -> dict:
    """Front_Bumper.usd를 임의 거치소 방위각(station_yaw_deg) 위 실차 정자세(+ 배치 오차)로 배치한다."""
    fpath = os.path.join(assets_dir, 'Front_Bumper.usd')
    sonata = os.path.join(assets_dir, 'Sonata_Maintenance_V5.usda')
    if not os.path.isfile(fpath):
        raise FileNotFoundError(f'Front_Bumper.usd not found: {fpath}')

    root_path = '/World/coop_bumper'
    root = UsdGeom.Xform.Define(stage, root_path).GetPrim()
    root.SetCustomDataByKey('coop:required_robots', int(required_robots))
    root.SetCustomDataByKey('coop:item_class', 'front_bumper')
    root.GetReferences().AddReference(fpath)

    n_mat = rebind_sonata_materials(stage, root, fpath, sonata)

    # 범퍼 로컬 +X(그릴 정면)가 진입하는 로봇(-v_st)을 마주보도록 station_yaw_deg - 180° 기준 (+ 실전 배치 회전 오차)
    yaw_deg = (float(station_yaw_deg) - 180.0) + float(yaw_offset_deg)
    xf = UsdGeom.Xformable(root)
    xf.ClearXformOpOrder()
    t_op = xf.AddTranslateOp()
    t_op.Set(Gf.Vec3d(float(bumper_xy[0]), float(bumper_xy[1]), 0.0))
    xf.AddRotateZOp().Set(yaw_deg)

    # 실제 월드 바운딩 박스 측정 후 바닥면이 stand_z + 0.008m에 초기 관통 없이 떠서 안착하도록 Z 배치
    bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    rng = bbc.ComputeWorldBound(root).ComputeAlignedRange()
    lo = np.array(rng.GetMin(), dtype=float)
    hi = np.array(rng.GetMax(), dtype=float)
    sz = hi - lo
    dz = (stand_z + 0.008) - lo[2]
    t_op.Set(Gf.Vec3d(float(bumper_xy[0]), float(bumper_xy[1]), float(dz)))

    # 배치 후 재측정 및 물리 속성 확인 (동적 8kg 강체 · 81개 convexHull swept-CCD는 PhysX TOI 지연 유발하므로 speculative 사용)
    bbc.Clear()
    rng2 = bbc.ComputeWorldBound(root).ComputeAlignedRange()
    lo2 = np.array(rng2.GetMin(), dtype=float)
    hi2 = np.array(rng2.GetMax(), dtype=float)
    center2 = 0.5 * (lo2 + hi2)

    rb_prim = None
    for p in Usd.PrimRange(root):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            rb_prim = p
            rb_api = UsdPhysics.RigidBodyAPI(p)
            rb_api.CreateRigidBodyEnabledAttr().Set(True)
            rb_api.CreateKinematicEnabledAttr().Set(False)
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
            prb.CreateEnableCCDAttr().Set(False)
            prb.CreateEnableSpeculativeCCDAttr().Set(True)
            prb.CreateLinearDampingAttr().Set(0.25)
            prb.CreateAngularDampingAttr().Set(0.35)
    if rb_prim is None:
        raise RuntimeError('Front_Bumper RigidBodyAPI not found')

    # 범퍼 표면 마찰 재질 (고무 패드와 max combine 시 높은 정지·운동 마찰 유지)
    bmat_path = '/World/coop_bumper_mat'
    bmat = UsdShade.Material.Define(stage, bmat_path)
    pm = UsdPhysics.MaterialAPI.Apply(bmat.GetPrim())
    pm.CreateStaticFrictionAttr().Set(1.10)
    pm.CreateDynamicFrictionAttr().Set(1.05)
    for p in Usd.PrimRange(root):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdShade.MaterialBindingAPI.Apply(p).Bind(bmat, UsdShade.Tokens.strongerThanDescendants, 'physics')

    # 추가 조명 (정비소 구석에서도 D455 RGB가 선명하도록)
    light = UsdLux.SphereLight.Define(stage, '/World/coop_work_light')
    light.CreateIntensityAttr().Set(80000.0)
    light.CreateRadiusAttr().Set(0.4)
    lxf = UsdGeom.Xformable(light.GetPrim())
    lxf.ClearXformOpOrder()
    lxf.AddTranslateOp().Set(Gf.Vec3d(float(bumper_xy[0]), float(bumper_xy[1]) - 1.2, 2.4))

    info = {
        'root_path': root_path,
        'rb_path': str(rb_prim.GetPath()),
        'rebound_materials': n_mat,
        'bbox_size_m': np.round(hi2 - lo2, 4).tolist(),
        'bbox_min_m': np.round(lo2, 4).tolist(),
        'bbox_max_m': np.round(hi2, 4).tolist(),
        'center_m': np.round(center2, 4).tolist(),
        'yaw_deg': yaw_deg,
        'required_robots_customdata': int(root.GetCustomDataByKey('coop:required_robots')),
    }
    log(f'Front_Bumper 배치 완료: size={info["bbox_size_m"]} m, z=[{lo2[2]:.3f}, {hi2[2]:.3f}] m, mats={n_mat}')
    return info


def configure_robot_drives(stage, robot_prim: str, finger_stiff: float, finger_damp: float, finger_max_f: float):
    """UR10e 공식 팔 게인 및 2F-140 고출력 파지 드라이브를 세션 레이어에 적용한다."""
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for jname, (stiff, damp, max_f) in OFFICIAL_ARM_DRIVES.items():
            jp = stage.GetPrimAtPath(f'{robot_prim}/joints/{jname}')
            if jp and jp.IsValid():
                d = UsdPhysics.DriveAPI.Apply(jp, 'angular')
                d.CreateTypeAttr().Set('force')
                d.CreateStiffnessAttr().Set(float(stiff))
                d.CreateDampingAttr().Set(float(damp))
                d.CreateMaxForceAttr().Set(float(max_f))
        fp = stage.GetPrimAtPath(f'{robot_prim}/joints/gripper_finger_joint')
        if fp and fp.IsValid():
            d = UsdPhysics.DriveAPI.Apply(fp, 'angular')
            d.CreateTypeAttr().Set('force')
            d.CreateStiffnessAttr().Set(float(finger_stiff))
            d.CreateDampingAttr().Set(float(finger_damp))
            d.CreateMaxForceAttr().Set(float(finger_max_f))


class CoopRobotHandle:
    """단일 Ridgeback + UR10e + 2F-140 제어 핸들 (메카넘 바퀴 + Lula IK + 2F-140)."""

    def __init__(self, name: str, robot_prim: str, world: World):
        self.name = name
        self.prim_path = robot_prim
        self.tcp_prim = f'{robot_prim}/gripper_center'
        self.cam_prim = f'{robot_prim}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
        self.base_link = f'{robot_prim}/base_link'
        self.ur_base = f'{robot_prim}/ur_base_link'
        self.world = world

        stage = omni.usd.get_context().get_stage()
        root = stage.GetPrimAtPath(robot_prim)
        prims = list(Usd.PrimRange(root))
        roots = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if len(roots) != 1:
            raise RuntimeError(f'{robot_prim}: expected 1 ArticulationRoot, found {len(roots)}')

        self.art = Articulation(str(roots[0].GetPath()))
        dof_names = list(self.art.dof_names)

        # 바퀴 DOF 인덱스
        self.wheel_idx = np.array([dof_names.index(w) for w in RIDGEBACK_WHEEL_NAMES], dtype=np.int32)

        # UR10e Lula IK
        config = interface_config_loader.load_supported_motion_policy_config('UR10e', 'RMPflow')
        self.ik = LulaKinematicsSolver(config['robot_description_path'], config['urdf_path'])
        self.arm_idx = np.array([dof_names.index('ur_' + n) for n in self.ik.get_joint_names()], dtype=np.int32)
        lower, upper = self.art.get_dof_limits()
        self.limits = np.column_stack((lower.numpy()[0], upper.numpy()[0]))

        # 그리퍼 주 관절 + mimic 관절
        f_idx = dof_names.index('gripper_finger_joint')
        f_path = next(p.GetPath() for p in prims if p.GetName() == 'gripper_finger_joint')
        opened, closed = self.limits[f_idx]
        f_indices = [f_idx]
        gearing, offsets = [1.0], [0.0]
        for p in prims:
            drive = UsdPhysics.DriveAPI(p, 'angular')
            mimic = PhysxSchema.PhysxMimicJointAPI(p, 'rotX')
            if drive and mimic and f_path in mimic.GetReferenceJointRel().GetTargets():
                f_indices.append(dof_names.index(str(p.GetName())))
                gearing.append(-mimic.GetGearingAttr().Get())
                offsets.append(-np.deg2rad(mimic.GetOffsetAttr().Get()))
        self.finger_idx = np.array(f_indices, dtype=np.int32)
        self.finger_gearing = np.asarray(gearing, dtype=float)
        self.finger_offsets = np.asarray(offsets, dtype=float)
        self.finger_open_rad = float(opened)
        self.finger_close_rad = float(closed)

        # tool0 -> gripper_center 고정 오프셋 계산
        tool_pos, tool_quat = world_pose(f'{robot_prim}/ur_tool0')
        tcp_pos, tcp_quat = world_pose(self.tcp_prim)
        self.tcp_offset = q_rot(q_inv(tool_quat), tcp_pos - tool_pos)
        self.tcp_rotation = q_mul(q_inv(tool_quat), tcp_quat)

        # 실측 기반 TCP 프레임 내 표준 파지 축 [close_ax, width_ax, app_ax] 및 D455 optical 축 캘리브레이션
        R_tcp = quat_to_rotm(tcp_quat)
        p_lpad, _ = world_pose(f'{robot_prim}/gripper_left_inner_finger_pad')
        p_rpad, _ = world_pose(f'{robot_prim}/gripper_right_inner_finger_pad')
        p_gbase, _ = world_pose(f'{robot_prim}/gripper_robotiq_140_base_link')
        close_loc = R_tcp.T @ (np.asarray(p_rpad, float) - np.asarray(p_lpad, float))
        close_loc /= np.linalg.norm(close_loc)
        app_loc = R_tcp.T @ (np.asarray(tcp_pos, float) - np.asarray(p_gbase, float))
        app_loc -= np.dot(app_loc, close_loc) * close_loc
        app_loc /= np.linalg.norm(app_loc)
        width_loc = np.cross(app_loc, close_loc)
        width_loc /= np.linalg.norm(width_loc)
        # B_canon_in_tcp 열벡터 = [close_loc, width_loc, app_loc] (det=+1)
        self.R_canon_in_tcp = np.column_stack([close_loc, width_loc, app_loc])

        p_cam, q_cam = world_pose(self.cam_prim)
        R_cam_opt = quat_to_rotm(q_cam) @ np.diag([1.0, -1.0, -1.0])
        self.R_cam_opt_in_tcp = R_tcp.T @ R_cam_opt
        self.p_cam_in_tcp = R_tcp.T @ (np.asarray(p_cam, float) - np.asarray(tcp_pos, float))

        self.nominal_ur_base_z = float(world_pose(self.ur_base)[0][2])
        self.q_cmd = self.get_arm_q()

    def tcp_rot_for_canonical_grasp(self, R_world_from_canon: np.ndarray) -> np.ndarray:
        """표준 파지 프레임 [close_x, width_y, approach_z]을 실제 TCP 월드 회전으로 변환한다."""
        return np.asarray(R_world_from_canon, float) @ self.R_canon_in_tcp.T

    def choose_unobstructed_obs_q(self, target_world: np.ndarray, side_sign: float,
                                  u_st: np.ndarray = None, v_st: np.ndarray = None,
                                  stand_height: float = 0.25) -> np.ndarray:
        """Lula FK로 임의 진입 방향(u_st, v_st) 및 상향 받침대(+0.25m)에서
        그리퍼 손가락이 상단 가장자리로 완전히 비켜나고 범퍼 전폭이 하단 중앙에 무가림 촬영되는 관절 자세를 선택한다."""
        ub_p, ub_q = world_pose(self.ur_base)
        self.ik.set_robot_base_pose(ub_p, ub_q)
        if v_st is None:
            ry = yaw_from_quat(ub_q)
            v_st = np.array([math.cos(ry), math.sin(ry)], dtype=float)
            u_st = np.array([math.sin(ry), -math.cos(ry)], dtype=float)
        R_tool_to_tcp = quat_to_rotm(self.tcp_rotation)
        best_score = -1e9
        best_q = _TRAVEL_Q.copy()
        best_info = None
        target_w = np.asarray(target_world, float)
        opt_cam_z = float(stand_height) + 0.64
        lift_elbow_grid = (
            (-68.0, 112.0), (-75.0, 115.0), (-82.0, 115.0),
            (-90.0, 115.0), (-98.0, 115.0), (-105.0, 115.0),
        )
        pan_grid = (-36.0, -28.0, -20.0, -12.0, 0.0, 12.0, 20.0, 28.0, 36.0)
        for pan_deg in pan_grid:
            for lift_deg, elbow_deg in lift_elbow_grid:
                for w1_deg in range(-165, 181, 10):
                    for w2_deg in (90.0, -90.0):
                        for w3_deg in (0.0, 90.0, -90.0, 180.0):
                            q = np.deg2rad([pan_deg, lift_deg, elbow_deg, w1_deg, w2_deg, w3_deg])
                            t_pos, t_rot = self.ik.compute_forward_kinematics('tool0', q)
                            R_tcp = t_rot @ R_tool_to_tcp
                            p_tcp = t_pos + t_rot @ self.tcp_offset
                            p_cam = p_tcp + R_tcp @ self.p_cam_in_tcp
                            R_opt = R_tcp @ self.R_cam_opt_in_tcp
                            # R_opt 열: [+X_right, +Y_down, +Z_view]
                            z_view = R_opt[:, 2]
                            up_img = -R_opt[:, 1]
                            to_tgt = target_w - p_cam
                            dist = float(np.linalg.norm(to_tgt))
                            if dist < 0.70 or dist > 2.35:
                                continue
                            z_proj = float(np.dot(z_view, to_tgt))
                            if z_proj <= 0.45:
                                continue
                            # 손가락은 이미지 상단(y_opt < 0)에 고정되므로, 범퍼 중심을 시선 중심보다 아래(y_ratio ≈ +0.21)에 배치해 손가락-범퍼 겹침을 원천 배제한다!
                            x_ratio = float(np.dot(R_opt[:, 0], to_tgt) / z_proj)
                            y_ratio = float(np.dot(R_opt[:, 1], to_tgt) / z_proj)
                            if abs(x_ratio) > 0.38 or y_ratio < 0.12 or y_ratio > 0.34:
                                continue
                            aim = z_proj / dist
                            up_align = float(up_img[2])
                            rel_xy = p_cam[:2] - np.asarray(ub_p[:2], float)
                            fwd_clear = float(np.dot(rel_xy, v_st))
                            lat_keep = float(side_sign * np.dot(rel_xy, u_st))
                            if aim < 0.80 or up_align < 0.70 or p_cam[2] < 0.76 or p_cam[2] > 1.15 or fwd_clear < 0.05 or lat_keep < -0.25:
                                continue
                            score = (
                                2.6 * aim
                                - 3.8 * abs(y_ratio - 0.21)
                                - 1.4 * abs(x_ratio)
                                + 0.9 * up_align
                                + 0.5 * min(fwd_clear, 0.45)
                                + 0.4 * np.clip(lat_keep / 0.25, -0.5, 1.0)
                                - 0.8 * abs(float(p_cam[2]) - opt_cam_z)
                                - 0.3 * abs(dist - 1.25)
                            )
                            if score > best_score:
                                best_score = score
                                best_q = q
                                best_info = (round(aim, 3), round(y_ratio, 3), round(dist, 2), np.round(p_cam, 2).tolist())
        log(f'  {self.name} FK 관찰 자세 선택: q_deg={np.round(np.rad2deg(best_q), 1).tolist()}, info(aim,y_off,dist,cam)={best_info}')
        return best_q

    def base_pose_xy_yaw(self):
        p, q = world_pose(self.base_link)
        return np.asarray(p[:2], dtype=float), yaw_from_quat(q), np.asarray(p, dtype=float)

    def base_tilt_deg(self) -> float:
        _, q = world_pose(self.base_link)
        r, p = roll_pitch_deg(q)
        return float(math.hypot(r, p))

    def tcp_pose_world(self):
        p, q = world_pose(self.tcp_prim)
        return np.asarray(p, dtype=float), quat_to_rotm(q), np.asarray(q, dtype=float)

    def shoulder_world(self) -> np.ndarray:
        p, _ = world_pose(self.ur_base)
        return np.asarray(p, dtype=float) + np.array([0.0, 0.0, 0.1807])

    def get_arm_q(self) -> np.ndarray:
        return self.art.get_dof_positions(dof_indices=self.arm_idx).numpy()[0].astype(float)

    def get_finger_rad(self) -> float:
        return float(self.art.get_dof_positions(dof_indices=self.finger_idx[:1]).numpy()[0][0])

    def set_wheel_rates(self, rates):
        self.art.set_dof_velocity_targets(np.asarray(rates, dtype=float), dof_indices=self.wheel_idx)

    def set_arm_q_smooth(self, q_target: np.ndarray, max_speed_rad_s: float = 1.4):
        dt = float(self.world.get_physics_dt())
        cur = self.art.get_dof_position_targets(dof_indices=self.arm_idx).numpy()[0].astype(float)
        step = np.clip(q_target - cur, -max_speed_rad_s * dt, max_speed_rad_s * dt)
        cmd = cur + step
        self.art.set_dof_position_targets(cmd, dof_indices=self.arm_idx)
        self.q_cmd = cmd

    def solve_ik_tcp(self, pos_w: np.ndarray, R_w: np.ndarray, warm_start: np.ndarray = None, base_comp: bool = True):
        quat_w = rotm_to_quat_wxyz(R_w)
        tool_quat = q_mul(quat_w, q_inv(self.tcp_rotation))
        tool_pos = np.asarray(pos_w, dtype=float) - q_rot(tool_quat, self.tcp_offset)
        ub_p, ub_q = world_pose(self.ur_base)
        if base_comp:
            self.ik.set_robot_base_pose(ub_p, ub_q)
        else:
            ub_yaw = yaw_from_quat(ub_q)
            q_flat = np.array([math.cos(0.5 * ub_yaw), 0.0, 0.0, math.sin(0.5 * ub_yaw)], dtype=float)
            p_flat = np.array([float(ub_p[0]), float(ub_p[1]), self.nominal_ur_base_z], dtype=float)
            self.ik.set_robot_base_pose(p_flat, q_flat)
        seed = self.get_arm_q() if warm_start is None else warm_start
        q_sol, ok = self.ik.compute_inverse_kinematics(
            'tool0', tool_pos, tool_quat, warm_start=seed,
            position_tolerance=0.002, orientation_tolerance=0.02,
        )
        if not ok:
            for fb_seed in (_GRASP_SEED_RAISED_Q, _GRASP_SEED_Q):
                q_sol, ok = self.ik.compute_inverse_kinematics(
                    'tool0', tool_pos, tool_quat, warm_start=fb_seed,
                    position_tolerance=0.003, orientation_tolerance=0.03,
                )
                if ok:
                    break
        if not ok:
            return None, False
        lim = self.limits[self.arm_idx]
        if not (np.all(q_sol >= lim[:, 0] - 1e-3) and np.all(q_sol <= lim[:, 1] + 1e-3)):
            return None, False
        return np.clip(q_sol, lim[:, 0], lim[:, 1]), True

    def set_finger_rad(self, target_rad: float):
        target_rad = float(np.clip(target_rad, self.finger_open_rad, self.finger_close_rad))
        targets = target_rad * self.finger_gearing + self.finger_offsets
        self.art.set_dof_position_targets(targets, dof_indices=self.finger_idx)


class CoopCollisionCategories:
    """2대 협동 로봇 + 픽업 거치대 + 수령 거치대 단계별 PhysX 실제 접촉 감사기."""

    PERMITTED = {
        'grasp_contact',
        'jaw_linkage_grasp_contact',
        'wheel_support',
        'pickup_support',
        'place_stand_support',
        'calibration_pad_contact',
    }
    PRE_LIFT_PHASES = {
        'init', 'settle', 'sweep', 'reopen',
        'approach_scan', 'approach_scan_settle',
        'observe_pose', 'observe_settle',
        'fold_for_final_approach', 'approach_final', 'approach_final_settle',
        'high_transit', 'over_bumper_transit', 'pregrasp',
        'leader_descend', 'follower_descend', 'leader_close', 'follower_close',
        'coop_lift',
    }
    PLACE_PHASES = {
        'coop_lower', 'coop_release', 'coop_retract_wing', 'coop_retract_up',
        'coop_fold_high', 'coop_fold_travel',
        'coop_retreat_base', 'coop_retreat_base_settle', 'place_verify',
    }
    GRASP_ACTIVE_PHASES = {
        'leader_close', 'follower_close', 'coop_lift', 'coop_hold',
        'transport_retreat', 'transport_maneuver', 'transport_dock',
        'transport_dock_settle', 'transport_pre_lower_check',
        'coop_lower', 'coop_release',
    }

    def __init__(self, stage, robot_path: str, peer_robot_path: str, item_path: str):
        self.peer_robot = peer_robot_path
        super().__init__(stage, robot_path, item_path)

    def _category(self, a: str, b: str):
        within = physics_collision._within
        self_a, self_b = within(a, self.robot), within(b, self.robot)
        peer_a, peer_b = within(a, self.peer_robot), within(b, self.peer_robot)

        if self_a and self_b:
            if self.step in ('sweep', 'reopen') and all('inner_finger_pad' in p for p in (a, b)):
                return 'calibration_pad_contact'
            return 'self'
        if (self_a and peer_b) or (self_b and peer_a):
            return 'robot_robot'
        # 상대 로봇 단독 접촉은 상대 로봇의 CoopCollisionAudit가 직접 감사하므로 중복 오분류(item_environment) 방지
        if peer_a or peer_b:
            return None
        if self_b:
            a, b, self_a = b, a, True
        if self_a:
            if within(b, self.item):
                if 'inner_finger_pad' in a:
                    return 'grasp_contact'
                # PR #35 동일 기준: 활성 파지 구간(close~release) 중 2F-140 핑거 4절 링크(inner_finger/inner_knuckle 단일 볼록껍질) 접촉은
                # jaw_linkage_grasp_contact로 별도 분리 기록하고, 진입/퇴각 중 접촉 및 손바닥·D455·팔·차체 접촉은 모두 robot_item 위반으로 감사한다.
                if self.step in self.GRASP_ACTIVE_PHASES and ('inner_finger/' in a or 'inner_knuckle/' in a or 'outer_finger/' in a):
                    return 'jaw_linkage_grasp_contact'
                return 'robot_item'
            if b == physics_collision.FLOOR and '/Rollers/' in a:
                return 'wheel_support'
            return 'robot_environment'
        if within(a, self.item) or within(b, self.item):
            other = b if within(a, self.item) else a
            if other.startswith('/World/items/fixture_bumper_stand/'):
                return 'pickup_support' if self.step in self.PRE_LIFT_PHASES else 'premature_pickup_stand_collision'
            if other.startswith('/World/items/fixture_place_stand/'):
                return 'place_stand_support' if self.step in self.PLACE_PHASES else 'premature_place_stand_collision'
            return 'item_environment'
        return None


class SceneRecorder:
    """외부 고정 카메라(광각 wide_iso + 픽업 후방 날개 rear_wing + 수령 거치대 place_stand)로
    런타임 USD 카메라 변형 없이 단일 활성 RP 전환 방식으로 전 과정을 캡처한다."""

    def __init__(self, stage, bumper_xy, out_frames_dir: str, enabled: bool = False,
                 place_xy=None, place_yaw_rad: float = math.pi / 2.0):
        self.enabled = bool(enabled)
        self.out_dir = out_frames_dir
        self.cams = {}
        self.rps = []
        self.seq = 0
        if not self.enabled:
            return
        cx, cy = float(bumper_xy[0]), float(bumper_xy[1])
        if place_xy is not None:
            px, py = float(place_xy[0]), float(place_xy[1])
            mx, my = 0.5 * (cx + px), 0.5 * (cy + py)
            wide_cfg = (
                np.array([mx + 1.85, my - 4.85, 2.55]),
                np.array([mx - 0.10, my - 0.65, 0.48]),
                13.8,
                11.5,
            )
        else:
            wide_cfg = (
                np.array([cx + 2.15, cy - 3.25, 1.78]),
                np.array([cx - 0.05, cy - 0.75, 0.46]),
                16.2,
                8.5,
            )
        views = {
            'wide_iso': wide_cfg,
            'rear_wing': (
                np.array([cx + 0.0, cy + 1.38, 1.58]),
                np.array([cx + 0.0, cy - 0.18, 0.54]),
                14.5,
                4.8,
            ),
        }
        if place_xy is not None:
            vp = np.array([math.cos(place_yaw_rad), math.sin(place_yaw_rad)], dtype=float)
            views['place_wing'] = (
                np.array([place_xy[0] + 1.42 * vp[0], place_xy[1] + 1.42 * vp[1], 1.58]),
                np.array([place_xy[0] - 0.16 * vp[0], place_xy[1] - 0.16 * vp[1], 0.50]),
                14.5,
                4.8,
            )
        self.out_dir = out_frames_dir
        self.cams = {}
        self.rps = []
        self.seq = 0
        for name, (eye, at, fl, far_c) in views.items():
            path = f'/World/_coop_rec_{name}'
            cam = UsdGeom.Camera.Define(stage, path)
            cam.CreateFocalLengthAttr(fl)
            cam.CreateHorizontalApertureAttr(20.955)
            cam.CreateVerticalApertureAttr(15.29)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.10, float(far_c)))
            m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*at), Gf.Vec3d(0, 0, 1)).GetInverse()
            xf = UsdGeom.Xformable(cam.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTransformOp().Set(m)
            rp = rep.create.render_product(path, (800, 520))
            ann = rep.AnnotatorRegistry.get_annotator('rgb')
            ann.attach(rp)
            rp.hydra_texture.set_updates_enabled(False)
            self.cams[name] = (rp, ann)
            self.rps.append((rp, ann))

    def snap(self, tag: str, warmup: int = 3, only_views=None):
        if not self.enabled:
            return {}
        saved = {}
        target_views = only_views if only_views is not None else tuple(self.cams.keys())
        for name in target_views:
            pair = self.cams.get(name)
            if pair is None:
                continue
            rp, ann = pair
            rp.hydra_texture.set_updates_enabled(True)
            for _ in range(max(2, warmup)):
                simulation_app.update()
            data = np.asarray(ann.get_data())
            rp.hydra_texture.set_updates_enabled(False)
            if data.size:
                fname = f'{self.seq:03d}_{name}_{tag}.png'
                fpath = os.path.join(self.out_dir, fname)
                Image.fromarray(data[:, :, :3].astype(np.uint8)).save(fpath)
                saved[name] = fpath
        self.seq += 1
        return saved

    def close(self):
        pass


_KEEP_ALIVE_RPS = []


def capture_wrist_rgbd_and_seg(stage, cam_prim: str, width: int = 640, target_classes=('front_bumper', 'rear_bumper'),
                               station_xy: np.ndarray = None, stand_height: float = 0.25):
    """손목 D455에서 RGB-D를 1회 촬영하고 CPU 전용 YOLO26s-seg로 범퍼 마스크 + 월드 3D 점군을 추출한다."""
    cam = UsdGeom.Camera(stage.GetPrimAtPath(cam_prim))
    f = float(cam.GetFocalLengthAttr().Get())
    hap = float(cam.GetHorizontalApertureAttr().Get())
    vap = float(cam.GetVerticalApertureAttr().Get())
    W = int(width)
    H = int(round(width * vap / hap))
    fx = W * f / hap
    fy = fx
    cx, cy = W / 2.0, H / 2.0

    rp = rep.create.render_product(cam_prim, (W, H))
    anns = {}
    for name in ('rgb', 'distance_to_image_plane', 'instance_id_segmentation'):
        a = rep.AnnotatorRegistry.get_annotator(
            name, init_params={'colorize': False} if 'segmentation' in name else None
        )
        a.attach(rp)
        anns[name] = a

    for _ in range(16):
        simulation_app.update()

    rgb = np.asarray(anns['rgb'].get_data())[:, :, :3].astype(np.uint8)
    depth = np.asarray(anns['distance_to_image_plane'].get_data(), dtype=np.float32)
    seg_gt = anns['instance_id_segmentation'].get_data()
    # 촬영 직후 업데이트만 일시정지(destroy 없이 동시 활성 뷰포트 수 <= 1 유지 -> SyntheticData 크래시 0 & TBB=1 교착 0)
    rp.hydra_texture.set_updates_enabled(False)

    # 카메라 optical 월드 자세 (+Z 시선, +X 오른쪽, +Y 아래)
    p_cam, q_cam = world_pose(cam_prim)
    R_wo = quat_to_rotm(q_cam) @ np.diag([1.0, -1.0, -1.0])
    t_wo = np.asarray(p_cam, dtype=float)

    # NOTE: Isaac Sim 5.1 Replicator에서 중간 rp.destroy() 호출 시 이후 world.step()에서
    # SyntheticData NodeObj 세그폴트가 발생하므로 destroy 하지 않고 종료 시 일괄 정리한다.
    _KEEP_ALIVE_RPS.append((rp, anns))

    # GT 범퍼 마스크 (평가 비교 전용 · 계획에는 YOLO 마스크 사용)
    gt_data = np.asarray(seg_gt['data'])
    gt_labels = seg_gt['info'].get('idToLabels', {})
    gt_ids = [int(k) for k, v in gt_labels.items() if '/World/coop_bumper' in str(v)]
    gt_mask = np.isin(gt_data, gt_ids) if gt_ids else np.zeros((H, W), dtype=bool)

    # 실센서 RGB-D 근거리 자기 손가락 마스킹 (D455 렌즈 전방 0.44m 이내는 고정 장착된 자체 그리퍼뿐이므로 배경 중앙색으로 마스킹 후 추론)
    self_near = np.isfinite(depth) & (depth > 0.005) & (depth < 0.44)
    rgb_for_seg = rgb.copy()
    if int(self_near.sum()) > 0:
        far_px = rgb[~self_near]
        bg_rgb = np.median(far_px, axis=0).astype(np.uint8) if len(far_px) > 100 else np.array([210, 212, 214], dtype=np.uint8)
        # 깊이 경계 3px 확장으로 손가락 실루엣 잔상까지 깔끔히 제거
        near_d = self_near.copy()
        for _ in range(3):
            p = near_d.copy()
            near_d[1:, :] |= p[:-1, :]
            near_d[:-1, :] |= p[1:, :]
            near_d[:, 1:] |= p[:, :-1]
            near_d[:, :-1] |= p[:, 1:]
        rgb_for_seg[near_d] = bg_rgb
    else:
        near_d = self_near

    # CPU 전용 YOLO26s-seg 추론 (VRAM 0 MiB!)
    mask_pred, conf, det_cls, meta = seg_bridge.predict_mask_cpu(
        rgb_for_seg, target_classes=target_classes, conf=0.12, imgsz=640
    )
    mask_pred = mask_pred & (~near_d)

    inter = int((mask_pred & gt_mask).sum())
    union = int((mask_pred | gt_mask).sum())
    mask_iou = (inter / union) if union > 0 else 0.0

    # 깊이 역투영 -> 월드 3D 점군 (경계 1px 침식으로 배경 점 제거)
    m_use = mask_pred.copy()
    if m_use.sum() > 100:
        m_er = m_use.copy()
        m_er[1:, :] &= m_use[:-1, :]
        m_er[:-1, :] &= m_use[1:, :]
        m_er[:, 1:] &= m_use[:, :-1]
        m_er[:, :-1] &= m_use[:, 1:]
        if m_er.sum() > 80:
            m_use = m_er

    vv, uu = np.nonzero(m_use)
    dd = depth[vv, uu].astype(float)
    # 손목 D455 앞 자기 그리퍼 손가락(dd <= 0.35m) 및 먼 배경 벽(dd >= 2.3m) 원천 배제
    ok = np.isfinite(dd) & (dd > 0.48) & (dd < 2.3)
    uu, vv, dd = uu[ok], vv[ok], dd[ok]
    if len(dd) > 0:
        # 전경 범퍼 클러스터만 추출 (배경 선반/벽 및 로봇 자기 팔 제거)
        d_med = float(np.percentile(dd, 45.0))
        fg = (dd >= max(0.48, d_med - 0.32)) & (dd <= d_med + 0.35)
        uu, vv, dd = uu[fg], vv[fg], dd[fg]
    if len(dd) > 0:
        xo = (uu + 0.5 - cx) * dd / fx
        yo = (vv + 0.5 - cy) * dd / fy
        Po = np.stack([xo, yo, dd], axis=1)
        Pw = (R_wo @ Po.T).T + t_wo
        # 하드코딩 월드 Y 대신 거치소 기준 반경(1.30m) + 높이 대역으로 전경 추출 -> 맵 어디에 놓여도 동일 동작!
        z_ok = (Pw[:, 2] >= float(stand_height) + 0.015) & (Pw[:, 2] <= float(stand_height) + 0.65)
        if station_xy is not None:
            st_xy = np.asarray(station_xy, dtype=float)[:2]
            r_ok = np.linalg.norm(Pw[:, :2] - st_xy[None, :], axis=1) <= 1.30
            z_ok = z_ok & r_ok
        if int(z_ok.sum()) >= 50:
            Pw = Pw[z_ok]
    else:
        Pw = np.zeros((0, 3), dtype=float)

    return {
        'rgb': rgb,
        'mask_pred': mask_pred,
        'mask_gt': gt_mask,
        'conf': float(conf),
        'detected_class': det_cls,
        'mask_iou': float(mask_iou),
        'pred_pixels': int(mask_pred.sum()),
        'gt_pixels': int(gt_mask.sum()),
        'points_world': Pw,
        'meta': meta,
    }


def attach_d6_joint(stage, robot_prim: str, bumper_rb_path: str, tag: str, is_follower: bool):
    """대조군(--grasp-mode d6)용 유연 D6 조인트 생성 (실제 마찰 파지 기본 모드에서는 미사용)."""
    jpath = f'/World/coop_d6_{tag}'
    j = UsdPhysics.Joint.Define(stage, jpath)
    b0 = f'{robot_prim}/gripper_robotiq_140_base_link'
    j.CreateBody0Rel().SetTargets([Sdf.Path(b0)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(bumper_rb_path)])
    p0, q0 = world_pose(b0)
    p1, q1 = world_pose(bumper_rb_path)
    rel_p = q_rot(q_inv(q0), p1 - p0)
    rel_q = q_mul(q_inv(q0), q1)
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in rel_p]))
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(rel_q[0]), float(rel_q[1]), float(rel_q[2]), float(rel_q[3])))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateBreakForceAttr().Set(1200.0)
    j.CreateBreakTorqueAttr().Set(200.0)
    for ax in ('transX', 'transY', 'transZ', 'rotX', 'rotY', 'rotZ'):
        drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), ax)
        drv.CreateTypeAttr().Set('force')
        if is_follower and ax in ('transX', 'transY'):
            drv.CreateStiffnessAttr().Set(18000.0)
            drv.CreateDampingAttr().Set(600.0)
        elif ax.startswith('trans'):
            drv.CreateStiffnessAttr().Set(65000.0)
            drv.CreateDampingAttr().Set(1200.0)
        else:
            drv.CreateStiffnessAttr().Set(4000.0)
            drv.CreateDampingAttr().Set(250.0)
    return jpath


def save_plan_figure(out_path: str, pts_world: np.ndarray, plan, leader_sh: np.ndarray, follower_sh: np.ndarray,
                     stand_xy, post_spacing: float):
    """최적 파지 축 산출 결과를 2D 평면도/정면도 PNG로 저장한다."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.6), dpi=130)
    # 1) Top view (X-Y)
    ax1.scatter(pts_world[::3, 0], pts_world[::3, 1], s=4, c='#64748b', alpha=0.55, label='Bumper 3D points')
    # Stand posts
    cx, cy = stand_xy
    for sx in (-post_spacing / 2.0, post_spacing / 2.0):
        ax1.add_patch(plt.Rectangle((cx + sx - 0.06, cy - 0.14), 0.12, 0.28, color='#f59e0b', alpha=0.45))
    ax1.scatter([leader_sh[0]], [leader_sh[1]], s=90, marker='s', c='#2563eb', label='Leader shoulder')
    ax1.scatter([follower_sh[0]], [follower_sh[1]], s=90, marker='s', c='#16a34a', label='Follower shoulder')
    pL, pF = np.asarray(plan.p_leader_world), np.asarray(plan.p_follower_world)
    ax1.scatter([pL[0]], [pL[1]], s=110, marker='*', c='#1d4ed8', label=f'Leader grasp (u={plan.u_leader_m:+.2f}m)')
    ax1.scatter([pF[0]], [pF[1]], s=110, marker='*', c='#15803d', label=f'Follower grasp (u={plan.u_follower_m:+.2f}m)')
    ax1.plot([pL[0], pF[0]], [pL[1], pF[1]], 'r--', lw=1.8, label=f'Grasp axis (span={plan.span_m:.2f}m)')
    ax1.set_aspect('equal')
    ax1.set_title('Top View (XY): Dual Optimal Grasp Axis')
    ax1.set_xlabel('World X (m)')
    ax1.set_ylabel('World Y (m)')
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=7.5, loc='best')

    # 2) Front view (X-Z)
    ax2.scatter(pts_world[::3, 0], pts_world[::3, 2], s=4, c='#64748b', alpha=0.55)
    for sx in (-post_spacing / 2.0, post_spacing / 2.0):
        ax2.add_patch(plt.Rectangle((cx + sx - 0.04, 0.0), 0.08, args.stand_height, color='#f59e0b', alpha=0.5))
    ax2.scatter([pL[0], pF[0]], [pL[2], pF[2]], s=120, marker='*', c=['#1d4ed8', '#15803d'])
    ax2.plot([pL[0], pF[0]], [pL[2], pF[2]], 'r--', lw=1.8)
    ax2.axhline(args.stand_height, color='#d97706', ls=':', lw=1.2, label=f'Stand top z={args.stand_height:.2f}m')
    ax2.set_title(
        f'Front View (XZ): Score={plan.total_score:.3f} | Thick=({plan.thickness_leader_m*1000:.0f}, {plan.thickness_follower_m*1000:.0f})mm'
    )
    ax2.set_xlabel('World X (m)')
    ax2.set_ylabel('World Z (m)')
    ax2.set_ylim(0.0, 1.15)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def make_gif(frames_dir: str, view_prefix: str, out_gif: str, duration_ms: int = 450):
    imgs = sorted(Path(frames_dir).glob(f'*_{view_prefix}_*.png'))
    if len(imgs) < 2:
        return None
    pil_imgs = [Image.open(p).convert('P', palette=Image.ADAPTIVE) for p in imgs]
    pil_imgs[0].save(out_gif, save_all=True, append_images=pil_imgs[1:], duration=duration_ms, loop=0)
    return out_gif


def run_demo(result, resources):
    class CoopCollisionAudit(CoopCollisionCategories, physics_collision.CollisionAudit):
        pass

    cfg_all = yaml.safe_load((COOP_DIR / 'coop_items.yaml').read_text(encoding='utf-8'))
    item_cfg = cfg_all['items']['front_bumper']
    assert item_cfg['required_robots'] == 2, 'front_bumper must require 2 robots'

    # ── 임의 위치·방위각 거치소 좌표계 (station_xy, station_yaw_deg) 및 수령 거치대 (place_xy, place_yaw_deg) 배치
    bumper_xy = np.array(args.station_xy, dtype=float)
    station_yaw_rad = math.radians(float(args.station_yaw_deg))
    nominal_bumper_yaw_rad = wrap_angle(station_yaw_rad - math.pi)
    v_st = np.array([math.cos(station_yaw_rad), math.sin(station_yaw_rad)], dtype=float)
    u_st = np.array([math.sin(station_yaw_rad), -math.cos(station_yaw_rad)], dtype=float)

    place_cfg = item_cfg.get('place_stand', {})
    place_xy = np.array(
        args.place_xy if args.place_xy is not None else place_cfg.get('default_xy', [-11.00, -4.85]),
        dtype=float,
    )
    place_yaw_deg = float(
        args.place_yaw_deg if args.place_yaw_deg is not None else place_cfg.get('default_yaw_deg', 72.0)
    )
    place_yaw_rad = math.radians(place_yaw_deg)
    v_place = np.array([math.cos(place_yaw_rad), math.sin(place_yaw_rad)], dtype=float)
    use_base_comp = (args.base_comp == 'on')
    use_admittance = (args.follower_mode == 'admittance')
    do_transport_place = (args.mode == 'pick_transport_place')

    half_scan = item_cfg['formation']['robot_spacing_m'] / 2.0    # 0.65 m (스캔 대형)
    half_flank = float(item_cfg['formation'].get('flank_half_span_m', 1.24))
    flank_setback = float(item_cfg['formation'].get('standoff_m', 0.66))
    scan_center = bumper_xy - 1.50 * v_st
    start_center = bumper_xy - 2.40 * v_st
    pick_center = bumper_xy - flank_setback * v_st
    leader_scan = [*(scan_center - half_scan * u_st).tolist(), station_yaw_rad]
    follower_scan = [*(scan_center + half_scan * u_st).tolist(), station_yaw_rad]
    leader_goal = [*(pick_center - half_flank * u_st).tolist(), station_yaw_rad]
    follower_goal = [*(pick_center + half_flank * u_st).tolist(), station_yaw_rad]
    leader_start = [*(start_center - (half_scan + 0.18) * u_st).tolist(), station_yaw_rad]
    follower_start = [*(start_center + (half_scan + 0.18) * u_st).tolist(), station_yaw_rad]

    # ── 1) 2대 로봇 스테이지 준비 & 열기 (World.reset() 전까지 simulation_app.update() 호출 금지!)
    stage_path = prepare_dual_robot_stage(args.usd, leader_start, follower_start)
    omni.usd.get_context().open_stage(stage_path)
    stage = omni.usd.get_context().get_stage()

    # 거치대 + Front_Bumper 배치 (로봇은 지정 거치소 bumper_xy만 알고 접근하며, 실제 범퍼는 u/v/yaw 배치 오차를 가질 수 있음)
    actual_bumper_xy = bumper_xy + float(args.bumper_offset_x) * u_st + float(args.bumper_offset_y) * v_st
    stand_center_xy = bumper_xy - 0.075 * v_st
    build_dual_post_stand(
        stage, stand_center_xy,
        stand_z=args.stand_height,
        post_spacing=item_cfg['stand']['post_spacing_m'],
        post_w=item_cfg['stand']['post_width_m'],
        saddle_depth=0.50,
        lip_h=0.015,
        station_yaw_rad=station_yaw_rad,
    )
    bumper_info = spawn_front_bumper(
        stage, actual_bumper_xy, args.stand_height, args.assets,
        required_robots=2, station_yaw_deg=args.station_yaw_deg, yaw_offset_deg=args.bumper_offset_yaw_deg,
    )
    if do_transport_place:
        place_stand_center_xy = place_xy - 0.075 * v_place
        build_receiving_bumper_stand(
            stage,
            place_stand_center_xy,
            stand_z=float(place_cfg.get('top_height_m', args.stand_height)),
            post_spacing=float(place_cfg.get('post_spacing_m', 0.76)),
            post_w=item_cfg['stand']['post_width_m'],
            saddle_w=float(place_cfg.get('saddle_width_m', 0.20)),
            saddle_depth=float(place_cfg.get('saddle_depth_m', 0.62)),
            lip_h=float(place_cfg.get('stopper_lip_m', 0.016)),
            station_yaw_rad=place_yaw_rad,
        )

    # 양 로봇 단일 하드웨어 런타임 조립 (PR #35 사양 100% 일치: UR 받침대 +0.25m + 2F-140 mimic 보강 + 공용 테이퍼 고무패드)
    phys_reports = {}
    pad_reports = {}
    hw_reports = {}
    eff_torsion = max(float(item_cfg['grasp']['pad_torsion_m']), 0.085)
    for rp in ('/World/robot1', '/World/robot2'):
        arm_raise_info = robot_hardware.raise_arm_mount(stage, rp, float(args.arm_raise))
        deinst_n = robot_hardware.deinstance_link_visuals(stage, rp)
        mimic_n = robot_hardware.configure_mimic_joints(
            stage, rp, freq=float(args.mimic_freq), damping=float(args.mimic_damping)
        )
        pad_reports[rp] = robot_hardware.apply_rubber_pads(
            stage,
            rp,
            mu=float(args.pad_mu),
            torsion=eff_torsion,
            compliant_k=float(args.pad_compliant_k),
            compliant_d=float(args.pad_compliant_d),
        )
        cap_info = robot_hardware.attach_rubber_caps(
            stage,
            rp,
            world_pose_fn=world_pose,
            pad_cap=args.pad_cap,
            cap_layer=float(args.cap_layer),
            cap_taper=float(args.cap_taper),
            torsion=eff_torsion,
        )
        phys_reports[rp] = physics_collision.configure_physics(stage, rp, bumper_info['rb_path'])
        # 고정 조립된 D455 브래킷 수직판(GraspBracketCollision_1)과 어댑터 고정 접면 필터 보완
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            src_ad = stage.GetPrimAtPath(f'{rp}/gripper_ur_to_robotiq_link')
            tgt_br1 = stage.GetPrimAtPath(f'{rp}/d455_bracket_link/GraspBracketCollision_1')
            if src_ad and tgt_br1:
                UsdPhysics.FilteredPairsAPI.Apply(src_ad).CreateFilteredPairsRel().AddTarget(tgt_br1.GetPath())
        configure_robot_drives(stage, rp, args.finger_stiffness, args.finger_damping, args.finger_max_force)
        hw_reports[rp] = {
            'arm_raise': arm_raise_info,
            'deinstanced_visuals': deinst_n,
            'mimic_joints_updated': mimic_n,
            'rubber_cap': cap_info,
        }
    log(
        f'단일 로봇 하드웨어 조립 완료: arm_raise={args.arm_raise}m, pad_cap={args.pad_cap}'
        f'({args.cap_layer*1000:.1f}->{ (args.cap_layer+args.cap_taper)*1000:.1f}mm), '
        f'mimic=({args.mimic_freq},{args.mimic_damping}), compliant=({args.pad_compliant_k},{args.pad_compliant_d})'
    )
    # 81개 convexHull 동적 범퍼의 swept CCD만 꺼서 PhysX TOI 무한지연 방지 (로봇 도구 speculative CCD는 유지)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        b_rb = stage.GetPrimAtPath(bumper_info['rb_path'])
        prb = PhysxSchema.PhysxRigidBodyAPI.Apply(b_rb)
        prb.CreateEnableCCDAttr().Set(False)
        prb.CreateEnableSpeculativeCCDAttr().Set(True)

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 30.0)
    world.reset()
    world.step(render=True)

    leader = CoopRobotHandle('robot1_leader', '/World/robot1', world)
    follower = CoopRobotHandle('robot2_follower', '/World/robot2', world)
    rec = SceneRecorder(
        stage,
        bumper_xy,
        FRAMES_DIR,
        enabled=args.record,
        place_xy=(place_xy if do_transport_place else None),
        place_yaw_rad=place_yaw_rad,
    )

    resources.callback(rec.close)

    # 접촉 감사기 (두 로봇 각각 · 로봇간 충돌 및 거치대 단계별 허용/비허용 정밀 분리)
    audits = {
        'leader': CoopCollisionAudit(stage, '/World/robot1', '/World/robot2', bumper_info['rb_path']),
        'follower': CoopCollisionAudit(stage, '/World/robot2', '/World/robot1', bumper_info['rb_path']),
    }

    result.update({
        'cad_metadata': {
            'item': 'front_bumper',
            'required_robots': bumper_info['required_robots_customdata'],
            'mass_kg': item_cfg['mass_kg'],
            'leader_id': 'robot1',
            'follower_id': 'robot2',
        },
        'bumper_spawn': bumper_info,
        'stand': {'xy': bumper_xy.tolist(), 'height_m': args.stand_height, 'post_spacing_m': item_cfg['stand']['post_spacing_m']},
        'place_stand': (
            {
                'xy': place_xy.tolist(),
                'yaw_deg': place_yaw_deg,
                'height_m': float(place_cfg.get('top_height_m', args.stand_height)),
                'post_spacing_m': float(place_cfg.get('post_spacing_m', 0.76)),
                'saddle_size_m': [float(place_cfg.get('saddle_width_m', 0.20)), float(place_cfg.get('saddle_depth_m', 0.62))],
            }
            if do_transport_place else None
        ),
        'approach': {},
        'perception': {},
        'grasp_plan': {},
        'lift_metrics': {},
        'transport_metrics': {},
        'place_metrics': {},
        'robot_hardware_runtime_only': hw_reports,
        'pad_reports': pad_reports,
    })

    trace_rows = []
    sim_t = 0.0
    dt = float(world.get_physics_dt())

    step_counter = 0

    def step_sim(phase: str, n_steps: int = 1, record_trace: bool = False, extra_diag: dict = None):
        nonlocal sim_t, step_counter
        for a in audits.values():
            a.step = phase
        for _ in range(n_steps):
            if (time.monotonic() - t_wall_start) > args.timeout:
                raise TimeoutError(f'wall_timeout_{args.timeout}s_at_{phase}')
            step_counter += 1
            world.step(render=(step_counter % 4 == 1))
            sim_t += dt
            if record_trace:
                bp, bq = world_pose(bumper_info['rb_path'])
                br, bpitch = roll_pitch_deg(bq)
                pL, _, _ = leader.tcp_pose_world()
                pF, _, _ = follower.tcp_pose_world()
                bL_xy_t, bL_yaw_t, _ = leader.base_pose_xy_yaw()
                bF_xy_t, bF_yaw_t, _ = follower.base_pose_xy_yaw()
                row = {
                    'sim_s': round(sim_t, 4),
                    'phase': phase,
                    'bumper_x_m': round(float(bp[0]), 5),
                    'bumper_y_m': round(float(bp[1]), 5),
                    'bumper_z_m': round(float(bp[2]), 5),
                    'bumper_roll_deg': round(br, 3),
                    'bumper_pitch_deg': round(bpitch, 3),
                    'leader_tcp_z_m': round(float(pL[2]), 5),
                    'follower_tcp_z_m': round(float(pF[2]), 5),
                    'gripper_span_m': round(float(np.linalg.norm(pF - pL)), 5),
                    'leader_finger_rad': round(leader.get_finger_rad(), 4),
                    'follower_finger_rad': round(follower.get_finger_rad(), 4),
                    'leader_base_x_m': round(float(bL_xy_t[0]), 5),
                    'leader_base_y_m': round(float(bL_xy_t[1]), 5),
                    'leader_base_yaw_deg': round(math.degrees(float(bL_yaw_t)), 3),
                    'follower_base_x_m': round(float(bF_xy_t[0]), 5),
                    'follower_base_y_m': round(float(bF_xy_t[1]), 5),
                    'follower_base_yaw_deg': round(math.degrees(float(bF_yaw_t)), 3),
                    'leader_base_tilt_deg': round(leader.base_tilt_deg(), 3),
                    'follower_base_tilt_deg': round(follower.base_tilt_deg(), 3),
                    'span_err_mm': round(float((extra_diag or {}).get('span_err_mm', 0.0)), 3),
                    'adm_xy_mm': round(float((extra_diag or {}).get('adm_xy_mm', 0.0)), 3),
                    'base_span_err_mm': round(float((extra_diag or {}).get('base_span_err_mm', 0.0)), 3),
                    'form_track_err_mm': round(float((extra_diag or {}).get('form_track_err_mm', 0.0)), 3),
                }
                trace_rows.append(row)

    def move_arms_to_q(qL_tgt, qF_tgt, phase: str, max_s: float = 3.5, speed: float = 1.3):
        steps = int(max_s / dt)
        for i in range(steps):
            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            if qL_tgt is not None:
                leader.set_arm_q_smooth(qL_tgt, speed)
            if qF_tgt is not None:
                follower.set_arm_q_smooth(qF_tgt, speed)
            step_sim(phase, 1, record_trace=(i % 6 == 0))
            okL = True if qL_tgt is None else (np.max(np.abs(leader.get_arm_q() - qL_tgt)) < np.deg2rad(2.5))
            okF = True if qF_tgt is None else (np.max(np.abs(follower.get_arm_q() - qF_tgt)) < np.deg2rad(2.5))
            if okL and okF:
                return True
        return False

    try:
        # ── STAGE 0: 초기 안정화 및 주행 자세 접기 (그리퍼 완전 개방 유지 -> 패드끼리 자기접촉 0!)
        log('Stage 0: 초기 안정화 및 그리퍼 개방 주행 자세 진입')
        leader.set_finger_rad(leader.finger_open_rad)
        follower.set_finger_rad(follower.finger_open_rad)
        move_arms_to_q(_TRAVEL_Q, _TRAVEL_Q, 'settle', max_s=2.5, speed=1.6)
        leader_empty_close_rad = float(leader.finger_close_rad)
        follower_empty_close_rad = float(follower.finger_close_rad)
        rec.snap('01_start_behind_bumper')

        def drive_pair_to(goal_L, goal_F, phase_name: str, snap_tag: str, max_s: float = 12.0, pos_tol: float = 0.035):
            drv_L = MecanumFormationDriver(goal_L[:2], goal_L[2], v_max=0.45, pos_tol_m=pos_tol, yaw_tol_rad=math.radians(3.0))
            drv_F = MecanumFormationDriver(goal_F[:2], goal_F[2], v_max=0.45, pos_tol_m=pos_tol, yaw_tol_rad=math.radians(3.0))
            ok_arr = False
            n_max = int(max_s / dt)
            snap_int = max(1, int(0.8 / dt))
            for si in range(n_max):
                lx, ly, _ = leader.base_pose_xy_yaw()
                fx, fy, _ = follower.base_pose_xy_yaw()
                wL, dL, _, _ = drv_L.compute(lx, ly)
                wF, dF, _, _ = drv_F.compute(fx, fy)
                leader.set_wheel_rates(wL)
                follower.set_wheel_rates(wF)
                leader.set_arm_q_smooth(_TRAVEL_Q, 1.0)
                follower.set_arm_q_smooth(_TRAVEL_Q, 1.0)
                step_sim(phase_name, 1, record_trace=(si % 12 == 0 or si >= n_max - 2))
                if si > 0 and si % snap_int == 0:
                    rec.snap(f'{snap_tag}_{si:04d}', warmup=2, only_views=('wide_iso',))
                if dL and dF:
                    ok_arr = True
                    break
            l_pre_xy, l_pre_yaw, _ = leader.base_pose_xy_yaw()
            f_pre_xy, f_pre_yaw, _ = follower.base_pose_xy_yaw()
            t_pre_zero = sim_t
            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            n_settle = max(1, int(round(0.45 / dt)))
            settle_samples = []
            for _ in range(n_settle):
                step_sim(phase_name + '_settle', 1, record_trace=True)
                ls_xy, ls_yaw, _ = leader.base_pose_xy_yaw()
                fs_xy, fs_yaw, _ = follower.base_pose_xy_yaw()
                settle_samples.append((
                    sim_t,
                    np.asarray(ls_xy, dtype=float).copy(),
                    float(ls_yaw),
                    np.asarray(fs_xy, dtype=float).copy(),
                    float(fs_yaw),
                ))
            def _stop_stats(pre_xy, pre_yaw, idx_xy, idx_yaw):
                if not settle_samples:
                    return {}
                end_t, end_xy, end_yaw = settle_samples[-1][0], settle_samples[-1][idx_xy], settle_samples[-1][idx_yaw]
                # 마지막 ~0.10s 창에서 최종 잔여 속도 계산
                k_tail = max(0, len(settle_samples) - max(2, int(round(0.10 / dt))))
                tail_t0, tail_xy0, tail_yaw0 = settle_samples[k_tail][0], settle_samples[k_tail][idx_xy], settle_samples[k_tail][idx_yaw]
                dt_tail = max(1e-6, end_t - tail_t0)
                final_v = float(np.linalg.norm(end_xy - tail_xy0)) / dt_tail
                final_w_deg = abs(math.degrees(wrap_angle(end_yaw - tail_yaw0))) / dt_tail
                disp_mm = float(np.linalg.norm(end_xy - np.asarray(pre_xy, dtype=float))) * 1000.0
                return {
                    'pre_zero_xy_m': [round(float(pre_xy[0]), 5), round(float(pre_xy[1]), 5)],
                    'pre_zero_yaw_deg': round(math.degrees(float(pre_yaw)), 3),
                    'post_settle_xy_m': [round(float(end_xy[0]), 5), round(float(end_xy[1]), 5)],
                    'post_settle_yaw_deg': round(math.degrees(float(end_yaw)), 3),
                    'settle_disp_mm': round(disp_mm, 3),
                    'tail_speed_m_s': round(final_v, 5),
                    'tail_yaw_rate_deg_s': round(final_w_deg, 4),
                    'window_sim_s': round(end_t - t_pre_zero, 4),
                    'samples': len(settle_samples),
                }
            result.setdefault('base_stop_checks', {})[phase_name] = {
                'arrived': ok_arr,
                'leader': _stop_stats(l_pre_xy, l_pre_yaw, 1, 2),
                'follower': _stop_stats(f_pre_xy, f_pre_yaw, 3, 4),
            }
            return ok_arr

        # ── STAGE 1A: 스캔 지점(1.50m 전방)까지 동반 이동 -> 전체 1.76m 범퍼 가림 없는 D455 인식
        log(f'Stage 1A: 스캔 위치까지 동반 접근 (Leader->{leader_scan[:2]}, Follower->{follower_scan[:2]})')
        l_start_xy, _, _ = leader.base_pose_xy_yaw()
        f_start_xy, _, _ = follower.base_pose_xy_yaw()
        arrived_scan = drive_pair_to(leader_scan, follower_scan, 'approach_scan', '02a_drive_to_scan', max_s=10.0)
        rec.snap('02b_at_scan_point')

        # ── STAGE 2: 손목 D455 관찰 자세(임의 방위각 u_st, v_st 기준 좌/우 분할 응시) & CPU YOLO26s-seg 범퍼 인식
        log('Stage 2: 손목 D455 가림 없는 관찰 자세 이동 및 CPU YOLO26s-seg 범퍼 인식 시작')
        bumper_view_L = np.array([*(bumper_xy - 0.24 * u_st).tolist(), args.stand_height + 0.27])
        bumper_view_F = np.array([*(bumper_xy + 0.24 * u_st).tolist(), args.stand_height + 0.27])
        q_obs_L = leader.choose_unobstructed_obs_q(
            bumper_view_L, -1.0, u_st=u_st, v_st=v_st, stand_height=args.stand_height
        )
        q_obs_F = follower.choose_unobstructed_obs_q(
            bumper_view_F, +1.0, u_st=u_st, v_st=v_st, stand_height=args.stand_height
        )
        # 그리퍼 완전 개방(0.0 rad) 상태로 패드 자기접촉 0 + 시선 피치 오프셋으로 범퍼를 손가락 아래 무가림 영역에 배치
        leader.set_finger_rad(leader.finger_open_rad)
        follower.set_finger_rad(follower.finger_open_rad)
        move_arms_to_q(q_obs_L, q_obs_F, 'observe_pose', max_s=3.5, speed=1.3)
        step_sim('observe_settle', int(0.3 / dt))
        rec.snap('03_observe_pose')

        seg_L = capture_wrist_rgbd_and_seg(stage, leader.cam_prim, width=640, target_classes=item_cfg['vision_classes'],
                                           station_xy=bumper_xy, stand_height=args.stand_height)
        seg_F = capture_wrist_rgbd_and_seg(stage, follower.cam_prim, width=640, target_classes=item_cfg['vision_classes'],
                                           station_xy=bumper_xy, stand_height=args.stand_height)

        ov_L = seg_bridge.render_mask_overlay(
            seg_L['rgb'], seg_L['mask_pred'],
            f"Leader D455: {seg_L['detected_class']} conf={seg_L['conf']:.2f} IoU={seg_L['mask_iou']:.2f}"
        )
        ov_F = seg_bridge.render_mask_overlay(
            seg_F['rgb'], seg_F['mask_pred'],
            f"Follower D455: {seg_F['detected_class']} conf={seg_F['conf']:.2f} IoU={seg_F['mask_iou']:.2f}"
        )
        Image.fromarray(ov_L).save(os.path.join(args.out, 'seg_leader_overlay.png'))
        Image.fromarray(ov_F).save(os.path.join(args.out, 'seg_follower_overlay.png'))

        # 두 시점의 Seg 3D 점군 융합
        pts_list = [p for p in (seg_L['points_world'], seg_F['points_world']) if len(p) > 0]
        seg_pts_fused = np.vstack(pts_list) if pts_list else np.zeros((0, 3), dtype=float)

        bp_gt, bq_gt = world_pose(bumper_info['rb_path'])
        yaw_gt = yaw_from_quat(bq_gt)
        cad_local = load_cad_bumper_vertices(args.assets)

        seg_ok = (len(seg_pts_fused) >= 200) and (max(seg_L['conf'], seg_F['conf']) >= 0.15)
        if seg_ok:
            cad_reg_world, com_seg, yaw_seg = register_cad_to_seg_points(
                cad_local, seg_pts_fused, nominal_yaw_rad=nominal_bumper_yaw_rad,
                seg_pts_L=seg_L['points_world'], seg_pts_F=seg_F['points_world'],
                stand_height_m=args.stand_height,
            )
            pos_err_mm = float(np.linalg.norm(com_seg[:2] - np.asarray(bp_gt[:2]))) * 1000.0
            yaw_err_deg = abs(math.degrees(wrap_angle(yaw_seg - yaw_gt)))
        else:
            cad_reg_world, com_seg, yaw_seg = None, None, None
            pos_err_mm, yaw_err_deg = None, None

        result['perception'] = {
            'seg_ok': seg_ok,
            'leader': {
                'detected_class': seg_L['detected_class'],
                'conf': round(seg_L['conf'], 4),
                'mask_iou': round(seg_L['mask_iou'], 4),
                'pred_pixels': seg_L['pred_pixels'],
                'gt_pixels': seg_L['gt_pixels'],
                'n_points_3d': int(len(seg_L['points_world'])),
            },
            'follower': {
                'detected_class': seg_F['detected_class'],
                'conf': round(seg_F['conf'], 4),
                'mask_iou': round(seg_F['mask_iou'], 4),
                'pred_pixels': seg_F['pred_pixels'],
                'gt_pixels': seg_F['gt_pixels'],
                'n_points_3d': int(len(seg_F['points_world'])),
            },
            'fused_points_3d': int(len(seg_pts_fused)),
            'seg_to_gt_xy_err_mm': None if pos_err_mm is None else round(pos_err_mm, 2),
            'seg_to_gt_yaw_err_deg': None if yaw_err_deg is None else round(yaw_err_deg, 2),
        }
        log(
            f'Stage 2 완료: seg_ok={seg_ok} | '
            f'L=({seg_L["detected_class"]}, conf={seg_L["conf"]:.3f}, IoU={seg_L["mask_iou"]:.3f}, pts={len(seg_L["points_world"])}) | '
            f'F=({seg_F["detected_class"]}, conf={seg_F["conf"]:.3f}, IoU={seg_F["mask_iou"]:.3f}, pts={len(seg_F["points_world"])}) | '
            f'pose_err={pos_err_mm}mm / {yaw_err_deg}deg'
        )
        if args.pose_source == 'seg' and not seg_ok:
            result['verdict'] = 'FAIL'
            result['reason'] = 'seg_recognition_failed'
            raise RuntimeError('YOLO26s-seg failed to recognize bumper from wrist D455 views')

        # ── STAGE 1B: 인식된 범퍼 실측 자세(com_seg, yaw_seg)에 맞춰 측면 정차 슬롯을 동적 재계산 후 진입
        if args.pose_source == 'seg' and seg_ok:
            leader_goal, follower_goal = compute_adaptive_flank_goals(
                com_seg[:2], yaw_seg, half_flank_m=half_flank, setback_m=flank_setback,
            )
        else:
            leader_goal, follower_goal = compute_adaptive_flank_goals(
                bp_gt[:2], yaw_gt, half_flank_m=half_flank, setback_m=flank_setback,
            )
        log(
            f'Stage 1B: 인식 기반 적응형 파지 슬롯 동반 진입 '
            f'(Leader->{np.round(leader_goal[:2], 3).tolist()} yaw={math.degrees(leader_goal[2]):.1f}deg, '
            f'Follower->{np.round(follower_goal[:2], 3).tolist()} yaw={math.degrees(follower_goal[2]):.1f}deg)'
        )
        move_arms_to_q(_TRAVEL_Q, _TRAVEL_Q, 'fold_for_final_approach', max_s=2.5, speed=1.4)
        arrived = drive_pair_to(
            leader_goal, follower_goal, 'approach_final', '04a_final_approach',
            max_s=args.final_approach_seconds, pos_tol=0.048,
        )
        l_park_xy, l_park_yaw, _ = leader.base_pose_xy_yaw()
        f_park_xy, f_park_yaw, _ = follower.base_pose_xy_yaw()
        base_spacing = float(np.linalg.norm(f_park_xy - l_park_xy))
        result['approach'] = {
            'arrived_scan': arrived_scan,
            'arrived': arrived,
            'leader_start_xy': np.round(l_start_xy, 4).tolist(),
            'follower_start_xy': np.round(f_start_xy, 4).tolist(),
            'leader_parked_xy': np.round(l_park_xy, 4).tolist(),
            'follower_parked_xy': np.round(f_park_xy, 4).tolist(),
            'leader_pos_err_m': round(float(np.linalg.norm(l_park_xy - np.array(leader_goal[:2]))), 4),
            'follower_pos_err_m': round(float(np.linalg.norm(f_park_xy - np.array(follower_goal[:2]))), 4),
            'leader_yaw_err_deg': round(math.degrees(wrap_angle(l_park_yaw - leader_goal[2])), 2),
            'follower_yaw_err_deg': round(math.degrees(wrap_angle(f_park_yaw - follower_goal[2])), 2),
            'robot_center_spacing_m': round(base_spacing, 4),
            'chassis_gap_m': round(base_spacing - 0.79, 4),
        }
        log(f'Stage 1B 완료: arrived={arrived}, L_err={result["approach"]["leader_pos_err_m"]*1000:.1f}mm, '
            f'F_err={result["approach"]["follower_pos_err_m"]*1000:.1f}mm, 차체간격={result["approach"]["chassis_gap_m"]*100:.1f}cm')
        if not arrived:
            mark_failure(result, 'final_approach_not_arrived')
            return
        rec.snap('04b_parked_ready_to_grasp')

        # ── STAGE 3: 논문 기반 양팔 최적 파지 축 계산
        log('Stage 3: 논문·연구 기반 양팔 최적 파지 축(Dual-Grasp Axis) 산출')
        if args.pose_source == 'seg':
            pts_for_plan = cad_reg_world
            com_for_plan = com_seg
        else:
            # GT 대조군: 실제 USD 자세로 변환된 CAD 정점
            R_gt = quat_to_rotm(bq_gt)
            pts_for_plan = (R_gt @ cad_local.T).T + np.asarray(bp_gt, dtype=float)
            com_for_plan = np.asarray(bp_gt, dtype=float)

        sh_L = leader.shoulder_world()
        sh_F = follower.shoulder_world()
        plan = compute_optimal_wing_grasp(
            pts_for_plan,
            leader_shoulder_world=sh_L,
            follower_shoulder_world=sh_F,
            known_com_world=com_for_plan,
            gripper_open_m=item_cfg['grasp']['gripper_open_inner_m'],
            lift_height_m=args.lift_height,
        )
        if not plan.ok:
            log(f'  Wing grasp fallback -> top-down: {plan.reason}')
            plan = compute_optimal_dual_grasp(
                pts_for_plan,
                leader_shoulder_world=sh_L,
                follower_shoulder_world=sh_F,
                known_com_world=com_for_plan,
                gripper_open_m=item_cfg['grasp']['gripper_open_inner_m'],
                thickness_min_m=item_cfg['grasp']['thickness_min_m'],
                thickness_max_m=item_cfg['grasp']['thickness_max_m'],
                stand_post_half_span_m=item_cfg['stand']['post_spacing_m'] / 2.0 + 0.05,
                target_span_m=item_cfg['grasp']['target_span_m'],
                lift_height_m=args.lift_height,
            )
        result['grasp_plan'] = plan.to_dict()
        if not plan.ok:
            result['verdict'] = 'FAIL'
            result['reason'] = f'dual_grasp_plan_failed:{plan.reason}'
            raise RuntimeError(result['reason'])

        save_plan_figure(
            os.path.join(args.out, 'grasp_plan_diag.png'),
            pts_for_plan, plan, sh_L, sh_F, bumper_xy, item_cfg['stand']['post_spacing_m'],
        )
        log(
            f'Stage 3 완료: uL={plan.u_leader_m:+.3f}m, uF={plan.u_follower_m:+.3f}m, '
            f'span={plan.span_m:.3f}m, thick=({plan.thickness_leader_m*1000:.1f}mm, {plan.thickness_follower_m*1000:.1f}mm), '
            f'wrist_d=({plan.leader_wrist_dist_m:.3f}m, {plan.follower_wrist_dist_m:.3f}m), score={plan.total_score:.3f}'
        )

        # ── STAGE 4: Leader-Follower 순차 파지 & 폐쇄 사슬 +15cm 들기 + 3초 유지
        log('Stage 4: Leader 선파지 -> Follower 순응 파지 -> 폐쇄 사슬 수직 들기 시작')
        bp_rest_stand, _ = world_pose(bumper_info['rb_path'])
        pL_grasp = np.asarray(plan.p_leader_world, dtype=float)
        pF_grasp = np.asarray(plan.p_follower_world, dtype=float)
        RL_grasp = leader.tcp_rot_for_canonical_grasp(np.asarray(plan.R_leader_world, dtype=float))
        RF_grasp = follower.tcp_rot_for_canonical_grasp(np.asarray(plan.R_follower_world, dtype=float))

        # 4-1. 팔을 바깥쪽 상공(z≈1.40m)으로 먼저 들어올려 범퍼와 완전 분리한 뒤, 범퍼 상공 고공 경유점을 거쳐 날개 뒤로 진입
        leader.set_finger_rad(leader.finger_open_rad)
        follower.set_finger_rad(follower.finger_open_rad)
        move_arms_to_q(_HIGH_OUT_L, _HIGH_OUT_F, 'high_transit', max_s=2.8, speed=1.3)

        v_front_ax = np.asarray(plan.front_axis_world, dtype=float)
        if plan.reason == 'ok_wing':
            pL_pre = pL_grasp + 0.14 * v_front_ax
            pF_pre = pF_grasp + 0.14 * v_front_ax
            pL_over = pL_pre.copy()
            pF_over = pF_pre.copy()
            pL_over[2] = max(pL_pre[2] + 0.22, args.stand_height + 0.56)
            pF_over[2] = max(pF_pre[2] + 0.22, args.stand_height + 0.56)
            qL_over, okLo = leader.solve_ik_tcp(pL_over, RL_grasp, warm_start=_HIGH_OUT_L)
            qF_over, okFo = follower.solve_ik_tcp(pF_over, RF_grasp, warm_start=_HIGH_OUT_F)
            if okLo and okFo:
                move_arms_to_q(qL_over, qF_over, 'over_bumper_transit', max_s=3.0, speed=1.1)
                rec.snap('05a_over_bumper_clear')
            else:
                log(f'  over_bumper IK skipped (L={okLo}, F={okFo})')
        else:
            pL_pre = pL_grasp + np.array([0.0, 0.0, 0.18])
            pF_pre = pF_grasp + np.array([0.0, 0.0, 0.18])

        qL_pre, okL = leader.solve_ik_tcp(pL_pre, RL_grasp, warm_start=leader.get_arm_q())
        qF_pre, okF = follower.solve_ik_tcp(pF_pre, RF_grasp, warm_start=follower.get_arm_q())
        if not (okL and okF):
            qL_pre, okL = leader.solve_ik_tcp(pL_pre, RL_grasp, warm_start=_GRASP_SEED_Q)
            qF_pre, okF = follower.solve_ik_tcp(pF_pre, RF_grasp, warm_start=_GRASP_SEED_Q)
        if not (okL and okF):
            result['verdict'] = 'FAIL'
            result['reason'] = f'ik_fail_pregrasp(L={okL}, F={okF})'
            raise RuntimeError(result['reason'])

        move_arms_to_q(qL_pre, qF_pre, 'pregrasp', max_s=3.2, speed=1.0)
        rec.snap('05_pregrasp_above_bumper')

        # 4-2. Leader 직선(Cartesian) 수평 슬라이드 선진입 -> Follower 직선 슬라이드 진입 -> 양쪽 대칭 압착
        # (한쪽이 먼저 최대 토크로 쥐어 반대쪽 날개가 뒤로 밀리는 현상을 막아 양쪽 모두 36mm 깊이로 대칭 파지!)
        n_slide = int(1.5 / dt)
        qL_dn = leader.get_arm_q()
        for i in range(n_slide):
            s_in = min_jerk((i + 1) / float(n_slide))
            pL_cur = (1.0 - s_in) * pL_pre + s_in * pL_grasp
            q_sol, ok_s = leader.solve_ik_tcp(pL_cur, RL_grasp, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
            if ok_s:
                qL_dn = q_sol
            leader.set_arm_q_smooth(qL_dn, 1.0)
            follower.set_arm_q_smooth(qF_pre, 0.8)
            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            step_sim('leader_descend', 1, record_trace=(i % 6 == 0))
        rec.snap('06_leader_at_grasp')

        # 4-3. Leader가 위치를 지키는 동안 Follower도 직선 슬라이드로 반대쪽 날개 36mm 깊이에 진입
        qF_dn = follower.get_arm_q()
        for i in range(n_slide):
            s_in = min_jerk((i + 1) / float(n_slide))
            pF_cur = (1.0 - s_in) * pF_pre + s_in * pF_grasp
            q_sol, ok_s = follower.solve_ik_tcp(pF_cur, RF_grasp, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
            if ok_s:
                qF_dn = q_sol
            leader.set_arm_q_smooth(qL_dn, 0.8)
            follower.set_arm_q_smooth(qF_dn, 1.0)
            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            step_sim('follower_descend', 1, record_trace=(i % 6 == 0))

        # 양쪽 그리퍼 하드스톱 정지각 안착 후 정적 포텐셜 예압 잠금:
        #   - 닫힘 상한 0.620rad (< 빈손 패드 자기접촉 0.648rad)로 self 충돌 0건과 과압착 수박씨 이탈을 동시에 차단하고,
        #   - 42mm 진입 평탄 수직벽(stall ~0.58~0.60rad)에서 최소 +0.020~0.032rad의 균일한 정적 예압을 확보한다.
        preload_rad = float(args.grip_preload_rad)
        max_hold_cap = min(leader.finger_close_rad - 0.080, 0.620)
        n_close = int(1.55 / dt)
        delay_steps = int(0.15 / dt)
        ramp_steps = float(0.80 / dt)
        for i in range(n_close):
            ph_c = 'leader_close' if i < delay_steps else 'follower_close'
            frac_L = min(1.0, (i + 1) / ramp_steps)
            frac_F = min(1.0, max(0.0, (i + 1 - delay_steps)) / ramp_steps)
            leader.set_finger_rad(leader.finger_open_rad + frac_L * (max_hold_cap - leader.finger_open_rad))
            follower.set_finger_rad(follower.finger_open_rad + frac_F * (max_hold_cap - follower.finger_open_rad))
            leader.set_arm_q_smooth(qL_dn, 0.8)
            follower.set_arm_q_smooth(qF_dn, 0.8)
            step_sim(ph_c, 1, record_trace=(i % 6 == 0))

        l_stall_rad = leader.get_finger_rad()
        f_stall_rad = follower.get_finger_rad()
        l_cmd_hold = min(max_hold_cap, l_stall_rad + preload_rad)
        f_cmd_hold = min(max_hold_cap, f_stall_rad + preload_rad)
        leader.set_finger_rad(l_cmd_hold)
        follower.set_finger_rad(f_cmd_hold)
        step_sim('follower_close', int(0.20 / dt), record_trace=True)
        log(
            f'  하드스톱 정지각 정적 예압 잠금: L_stall={l_stall_rad:.4f} -> hold={l_cmd_hold:.4f}rad, '
            f'F_stall={f_stall_rad:.4f} -> hold={f_cmd_hold:.4f}rad (preload={preload_rad:.3f}rad)'
        )
        if args.grasp_mode == 'd6':
            attach_d6_joint(stage, '/World/robot1', bumper_info['rb_path'], 'leader', is_follower=False)
            attach_d6_joint(stage, '/World/robot2', bumper_info['rb_path'], 'follower', is_follower=True)
        rec.snap('08_both_grasped')

        # 4-4. 폐쇄 사슬 상대 변환 잠금 (Leader 실측 FK 기준!)
        pL0, RL0, _ = leader.tcp_pose_world()
        pF0, RF0, _ = follower.tcp_pose_world()
        bp_before, bq_before = world_pose(bumper_info['rb_path'])
        coord = LeaderFollowerCoordinator(
            AdmittanceConfig(enabled=use_admittance, kp_xy=0.35, lpf_alpha=0.12, max_comp_xy_m=0.015, stiff_z=True)
        )
        rel_lock = coord.lock_grasp_relation(pL0, RL0, pF0, RF0)
        log(
            f'폐쇄 사슬 잠금: initial_span={rel_lock["initial_span_m"]:.4f}m, bumper_z0={bp_before[2]:.4f}m '
            f'(base_comp={args.base_comp}, follower_mode={args.follower_mode})'
        )

        # 4-5. 협동 수직 들기 (+lift_height over 2.8s)
        lift_dur = 2.8
        n_lift = int(lift_dur / dt)
        max_span_err = 0.0
        max_adm_xy = 0.0
        max_tilt = 0.0
        ik_fail_lift = 0
        for i in range(n_lift):
            s_prog = (i + 1) / float(n_lift)
            pL_des, RL_des = coord.leader_lift_target(s_prog, args.lift_height)
            pL_m, RL_m, _ = leader.tcp_pose_world()
            pF_m, _, _ = follower.tcp_pose_world()
            pF_des, RF_des, diag = coord.follower_target_from_leader(pL_m, RL_m, pF_m)

            qL_s, okLs = leader.solve_ik_tcp(pL_des, RL_des, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
            qF_s, okFs = follower.solve_ik_tcp(pF_des, RF_des, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
            if okLs:
                leader.set_arm_q_smooth(qL_s, 1.0)
            else:
                ik_fail_lift += 1
            if okFs:
                follower.set_arm_q_smooth(qF_s, 1.0)
            else:
                ik_fail_lift += 1

            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            step_sim('coop_lift', 1, record_trace=(i % 4 == 0), extra_diag=diag)

            max_span_err = max(max_span_err, abs(diag['span_err_mm']))
            max_adm_xy = max(max_adm_xy, abs(diag['adm_xy_mm']))
            _, bq_now = world_pose(bumper_info['rb_path'])
            r_now, p_now = roll_pitch_deg(bq_now)
            max_tilt = max(max_tilt, math.hypot(r_now, p_now))

            if i == n_lift // 2:
                rec.snap('09_lifting_mid', warmup=1)

        rec.snap('10_lifted_top')

        # 4-6. 공중 유지 확인 (hold_seconds)
        n_hold = int(args.hold_seconds / dt)
        bp_top, bq_top = world_pose(bumper_info['rb_path'])
        pL_top_des, RL_top_des = coord.leader_lift_target(1.0, args.lift_height)
        for i in range(n_hold):
            pL_m, RL_m, _ = leader.tcp_pose_world()
            pF_m, _, _ = follower.tcp_pose_world()
            pF_des, RF_des, diag = coord.follower_target_from_leader(pL_m, RL_m, pF_m)
            qL_s, okLs = leader.solve_ik_tcp(pL_top_des, RL_top_des, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
            qF_s, okFs = follower.solve_ik_tcp(pF_des, RF_des, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
            if okLs:
                leader.set_arm_q_smooth(qL_s, 0.8)
            if okFs:
                follower.set_arm_q_smooth(qF_s, 0.8)
            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            step_sim('coop_hold', 1, record_trace=(i % 6 == 0), extra_diag=diag)
            max_span_err = max(max_span_err, abs(diag['span_err_mm']))
            max_adm_xy = max(max_adm_xy, abs(diag['adm_xy_mm']))
            _, bq_now = world_pose(bumper_info['rb_path'])
            r_now, p_now = roll_pitch_deg(bq_now)
            max_tilt = max(max_tilt, math.hypot(r_now, p_now))

        rec.snap('11_hold_complete')
        bp_hold_end, bq_hold_end = world_pose(bumper_info['rb_path'])
        r_hold_end, p_hold_end = roll_pitch_deg(bq_hold_end)
        dz_lifted = float(bp_hold_end[2] - bp_rest_stand[2])
        dz_from_lock = float(bp_hold_end[2] - bp_before[2])
        hold_sag_mm = float((bp_top[2] - bp_hold_end[2]) * 1000.0)

        l_hold_xy, l_hold_yaw, _ = leader.base_pose_xy_yaw()
        f_hold_xy, f_hold_yaw, _ = follower.base_pose_xy_yaw()
        l_drift_mm = float(np.linalg.norm(l_hold_xy - l_park_xy)) * 1000.0
        f_drift_mm = float(np.linalg.norm(f_hold_xy - f_park_xy)) * 1000.0

        l_f_rad = leader.get_finger_rad()
        f_f_rad = follower.get_finger_rad()

        def _both_pads_clamping_in_phase(audit_obj, phase_key: str) -> bool:
            ev = audit_obj.events.get(phase_key, {})
            has_l = any(
                cat == 'grasp_contact' and ('gripper_left_inner_finger_pad' in a or 'gripper_left_inner_finger_pad' in b)
                for (cat, a, b) in ev
            )
            has_r = any(
                cat == 'grasp_contact' and ('gripper_right_inner_finger_pad' in a or 'gripper_right_inner_finger_pad' in b)
                for (cat, a, b) in ev
            )
            return bool(has_l and has_r)

        l_both_pads = _both_pads_clamping_in_phase(audits['leader'], 'coop_hold')
        f_both_pads = _both_pads_clamping_in_phase(audits['follower'], 'coop_hold')
        l_clamp_limit = leader_empty_close_rad - 0.012
        f_clamp_limit = follower_empty_close_rad - 0.012
        true_pad_clamped = (
            (0.05 < l_f_rad < l_clamp_limit)
            and (0.05 < f_f_rad < f_clamp_limit)
            and l_both_pads
            and f_both_pads
        )
        lifted_ok = (
            true_pad_clamped
            and (dz_lifted >= 0.65 * args.lift_height)
            and (hold_sag_mm < 20.0)
            and (math.hypot(r_hold_end, p_hold_end) < 18.0)
        )
        result['lift_metrics'] = {
            'grasp_mode': args.grasp_mode,
            'pose_source': args.pose_source,
            'base_comp': args.base_comp,
            'follower_mode': args.follower_mode,
            'true_pad_clamped': true_pad_clamped,
            'leader_both_pads_in_hold': l_both_pads,
            'follower_both_pads_in_hold': f_both_pads,
            'leader_finger_rad': round(l_f_rad, 4),
            'follower_finger_rad': round(f_f_rad, 4),
            'leader_empty_close_rad': round(leader_empty_close_rad, 4),
            'follower_empty_close_rad': round(follower_empty_close_rad, 4),
            'finger_full_close_rad': round(leader.finger_close_rad, 4),
            'bumper_z_rest_stand_m': round(float(bp_rest_stand[2]), 4),
            'bumper_z_at_lock_m': round(float(bp_before[2]), 4),
            'bumper_z_top_m': round(float(bp_top[2]), 4),
            'bumper_z_end_m': round(float(bp_hold_end[2]), 4),
            'bumper_dz_lifted_m': round(dz_lifted, 4),
            'bumper_dz_from_lock_m': round(dz_from_lock, 4),
            'hold_sag_mm': round(hold_sag_mm, 2),
            'final_roll_deg': round(r_hold_end, 2),
            'final_pitch_deg': round(p_hold_end, 2),
            'max_tilt_deg': round(max_tilt, 2),
            'max_span_err_mm': round(max_span_err, 2),
            'max_admittance_xy_mm': round(max_adm_xy, 2),
            'leader_base_drift_mm': round(l_drift_mm, 2),
            'follower_base_drift_mm': round(f_drift_mm, 2),
            'ik_fail_steps_during_lift': ik_fail_lift,
            'lifted_ok': lifted_ok,
        }
        log(
            f'Stage 4 완료: lifted_ok={lifted_ok} | clamped={true_pad_clamped} finger=({l_f_rad:.3f},{f_f_rad:.3f})rad | '
            f'dz={dz_lifted*100:.1f}cm, sag={hold_sag_mm:.1f}mm, roll={r_hold_end:.2f}deg'
        )
        if not lifted_ok:
            result['verdict'] = 'FAIL'
            result['reason'] = (
                f'lift_failed:clamped={true_pad_clamped}(L={l_f_rad:.3f},F={f_f_rad:.3f}),'
                f'dz={dz_lifted:.3f}m,sag={hold_sag_mm:.1f}mm,tilt={math.hypot(r_hold_end,p_hold_end):.1f}deg'
            )
            raise RuntimeError(result['reason'])

        # ── STAGE 5 & 6: 폐쇄 사슬 + Leader-Follower 대형 주행/회전 운반 및 수령 거치대 안착
        if do_transport_place:
            tr_cfg = item_cfg.get('transport', {})
            transport_ctrl = FormationTransportController(
                kp_xy=1.65, kp_rel=0.85, kp_yaw=2.1, v_max=0.38, w_max=0.38,
            )
            est_b_xy = np.asarray(plan.frame_origin_world[:2], dtype=float)
            est_b_v = np.asarray(plan.front_axis_world[:2], dtype=float)
            form_lock = transport_ctrl.lock_formation(
                l_hold_xy, l_hold_yaw, f_hold_xy, f_hold_yaw,
                pL_top_des, RL_top_des,
                est_bumper_xy=est_b_xy, est_bumper_v_axis=est_b_v,
            )
            segments = transport_ctrl.plan_waypoints_to_place(
                place_xy,
                place_yaw_rad,
                retreat_m=float(tr_cfg.get('retreat_m', 1.05)),
                v_cruise=float(tr_cfg.get('v_cruise_m_s', 0.28)),
                w_cruise=float(tr_cfg.get('w_cruise_rad_s', 0.22)),
                corridor_waypoints=[
                    (x, y, math.radians(yaw)) for x, y, yaw in args.corridor_waypoint or []
                ],
            )
            log(
                f'Stage 5: 폐쇄 사슬 대형 운반 시작 -> place_xy={place_xy.tolist()} yaw={place_yaw_deg:.1f}deg '
                f'(base_span0={form_lock["base_span0_m"]:.3f}m, segments={[ (s["name"], s["duration_s"]) for s in segments ]})'
            )

            # 주행·회전 중 2.4m 양 베이스 동기화 회전각을 폐쇄 사슬에 전달하고 수평 어드미턴스 흡수폭(±30mm) 확보
            if use_admittance:
                coord.adm.kp_xy = 0.50
                coord.adm.lpf_alpha = 0.18
                coord.adm.max_comp_xy_m = 0.030

            tr_max_span_err = 0.0
            tr_max_base_span_err = 0.0
            tr_max_form_track_err = 0.0
            tr_max_roll = 0.0
            tr_max_base_tilt = 0.0
            tr_min_bumper_z = float(bp_hold_end[2])
            tr_travel_dist = 0.0
            prev_bp_xy = np.asarray(bp_hold_end[:2], dtype=float)
            ik_fail_transport = 0

            for seg_idx, seg in enumerate(segments):
                seg_name = seg['name']
                n_seg = int(seg['duration_s'] / dt)
                for i in range(n_seg):
                    tau = (i + 1) / float(n_seg)
                    bL_xy, yL, _ = leader.base_pose_xy_yaw()
                    bF_xy, yF, _ = follower.base_pose_xy_yaw()
                    wL, wF, pL_des, RL_des, fdiag = transport_ctrl.step_segment(
                        tau, seg['duration_s'],
                        seg['c_start'], seg['dtheta_start'],
                        seg['c_end'], seg['dtheta_end'],
                        bL_xy, yL, bF_xy, yF,
                        obj_dz=0.0,
                    )
                    pL_m, RL_m, _ = leader.tcp_pose_world()
                    pF_m, _, _ = follower.tcp_pose_world()
                    pF_des, RF_des, cdiag = coord.follower_target_from_leader(
                        pL_m, RL_m, pF_m, dtheta_override=fdiag['form_dtheta_rad'],
                    )

                    qL_s, okLs = leader.solve_ik_tcp(pL_des, RL_des, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
                    qF_s, okFs = follower.solve_ik_tcp(pF_des, RF_des, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
                    if okLs:
                        leader.set_arm_q_smooth(qL_s, 2.0)
                    else:
                        ik_fail_transport += 1
                    if okFs:
                        follower.set_arm_q_smooth(qF_s, 2.0)
                    else:
                        ik_fail_transport += 1

                    leader.set_wheel_rates(wL)
                    follower.set_wheel_rates(wF)
                    step_sim(seg_name, 1, record_trace=(i % 8 == 0), extra_diag={**cdiag, **fdiag})

                    bp_now, bq_now = world_pose(bumper_info['rb_path'])
                    r_now, _ = roll_pitch_deg(bq_now)
                    tr_travel_dist += float(np.linalg.norm(np.asarray(bp_now[:2]) - prev_bp_xy))
                    prev_bp_xy = np.asarray(bp_now[:2], dtype=float)
                    tr_min_bumper_z = min(tr_min_bumper_z, float(bp_now[2]))
                    tr_max_span_err = max(tr_max_span_err, abs(cdiag['span_err_mm']))
                    tr_max_base_span_err = max(tr_max_base_span_err, abs(fdiag['base_span_err_mm']))
                    tr_max_form_track_err = max(tr_max_form_track_err, abs(fdiag['form_track_err_mm']))
                    tr_max_roll = max(tr_max_roll, abs(r_now))
                    tr_max_base_tilt = max(tr_max_base_tilt, leader.base_tilt_deg(), follower.base_tilt_deg())

                    if i == n_seg // 2:
                        rec.snap(f'12_{seg_idx}_{seg_name}_mid', warmup=2, only_views=('wide_iso',))
                rec.snap(
                    f'12_{seg_idx}_{seg_name}_end',
                    warmup=2,
                    only_views=('wide_iso', 'place_wing') if seg_name == 'transport_dock' else ('wide_iso',),
                )

            # 수령 거치대 상공 미세 정렬 안정화 (1.0s)
            last_seg = segments[-1]
            for i in range(int(1.0 / dt)):
                bL_xy, yL, _ = leader.base_pose_xy_yaw()
                bF_xy, yF, _ = follower.base_pose_xy_yaw()
                wL, wF, pL_des, RL_des, fdiag = transport_ctrl.step_segment(
                    1.0, 1.0,
                    last_seg['c_end'], last_seg['dtheta_end'],
                    last_seg['c_end'], last_seg['dtheta_end'],
                    bL_xy, yL, bF_xy, yF,
                    obj_dz=0.0,
                )
                pL_m, RL_m, _ = leader.tcp_pose_world()
                pF_m, _, _ = follower.tcp_pose_world()
                pF_des, RF_des, cdiag = coord.follower_target_from_leader(
                    pL_m, RL_m, pF_m, dtheta_override=fdiag['form_dtheta_rad'],
                )
                qL_s, okLs = leader.solve_ik_tcp(pL_des, RL_des, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
                qF_s, okFs = follower.solve_ik_tcp(pF_des, RF_des, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
                if okLs:
                    leader.set_arm_q_smooth(qL_s, 1.4)
                if okFs:
                    follower.set_arm_q_smooth(qF_s, 1.4)
                leader.set_wheel_rates(wL)
                follower.set_wheel_rates(wF)
                step_sim('transport_dock_settle', 1, record_trace=(i % 6 == 0), extra_diag={**cdiag, **fdiag})

            leader.set_wheel_rates([0, 0, 0, 0])
            follower.set_wheel_rates([0, 0, 0, 0])
            step_sim('transport_pre_lower_check', int(0.35 / dt), record_trace=True)
            rec.snap('13_above_place_stand', only_views=('wide_iso', 'place_wing'))

            bp_pre_lower, bq_pre_lower = world_pose(bumper_info['rb_path'])
            r_pre_lower, _ = roll_pitch_deg(bq_pre_lower)
            l_f_pre_lower = leader.get_finger_rad()
            f_f_pre_lower = follower.get_finger_rad()
            l_pads_transport = _both_pads_clamping_in_phase(audits['leader'], 'transport_pre_lower_check')
            f_pads_transport = _both_pads_clamping_in_phase(audits['follower'], 'transport_pre_lower_check')
            transport_clamped = (
                (0.05 < l_f_pre_lower < l_clamp_limit)
                and (0.05 < f_f_pre_lower < f_clamp_limit)
                and l_pads_transport
                and f_pads_transport
            )
            # 주행 구간 중 범퍼가 바닥/거치대와 접촉 없이 완전 공중 부양 상태로 운반됐는지 감사
            airborne_phases = ('transport_retreat', 'transport_maneuver', 'transport_dock')
            premature_env_touch = any(
                cat in (
                    'item_environment',
                    'pickup_support',
                    'premature_pickup_stand_collision',
                    'premature_place_stand_collision',
                )
                for a_obj in audits.values()
                for ph in airborne_phases
                for (cat, _, _) in a_obj.events.get(ph, {})
            )
            transport_ok = (
                transport_clamped
                and (not premature_env_touch)
                and ((float(bp_pre_lower[2]) - float(bp_rest_stand[2])) >= 0.08)
                and (tr_max_roll < 5.0)
            )
            result['transport_metrics'] = {
                'transport_clamped_at_dest': transport_clamped,
                'leader_both_pads_at_dest': l_pads_transport,
                'follower_both_pads_at_dest': f_pads_transport,
                'leader_finger_rad_at_dest': round(l_f_pre_lower, 4),
                'follower_finger_rad_at_dest': round(f_f_pre_lower, 4),
                'premature_stand_or_floor_touch': premature_env_touch,
                'travel_distance_m': round(tr_travel_dist, 4),
                'net_displacement_m': round(float(np.linalg.norm(np.asarray(bp_pre_lower[:2]) - np.asarray(bp_hold_end[:2]))), 4),
                'bumper_z_at_dest_hover_m': round(float(bp_pre_lower[2]), 4),
                'min_bumper_z_during_transport_m': round(tr_min_bumper_z, 4),
                'max_roll_during_transport_deg': round(tr_max_roll, 2),
                'roll_at_dest_hover_deg': round(r_pre_lower, 2),
                'max_gripper_span_err_mm': round(tr_max_span_err, 2),
                'max_base_span_err_mm': round(tr_max_base_span_err, 2),
                'max_formation_track_err_mm': round(tr_max_form_track_err, 2),
                'max_base_tilt_deg': round(tr_max_base_tilt, 3),
                'ik_fail_steps_during_transport': ik_fail_transport,
                'transport_ok': transport_ok,
            }
            log(
                f'Stage 5 완료: transport_ok={transport_ok} | dist={tr_travel_dist:.2f}m | '
                f'clamped={transport_clamped} | hover_z={bp_pre_lower[2]:.3f}m | '
                f'max_roll={tr_max_roll:.2f}deg | max_span_err={tr_max_span_err:.2f}mm'
            )

            # ── STAGE 6: 수령 거치대 폐쇄 사슬 수직 하강 · 개방 · 후방 날개 직선 이탈 · 복귀 및 안착 검증
            log('Stage 6: 수령 거치대 수직 하강 · 그리퍼 개방 · 후방 직선 퇴각 시작')
            bL_dock_xy, yL_dock, _ = leader.base_pose_xy_yaw()
            bF_dock_xy, yF_dock, _ = follower.base_pose_xy_yaw()
            n_lower = int(2.8 / dt)
            for i in range(n_lower):
                s_dn = min_jerk((i + 1) / float(n_lower))
                dz_now = -s_dn * args.lift_height
                pL_des, RL_des, dtheta_low = transport_ctrl.leader_target_from_measured_bases(
                    bL_dock_xy, bF_dock_xy, obj_dz=dz_now,
                )
                pL_m, RL_m, _ = leader.tcp_pose_world()
                pF_m, _, _ = follower.tcp_pose_world()
                pF_des, RF_des, cdiag = coord.follower_target_from_leader(
                    pL_m, RL_m, pF_m, dtheta_override=dtheta_low,
                )
                qL_s, okLs = leader.solve_ik_tcp(pL_des, RL_des, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
                qF_s, okFs = follower.solve_ik_tcp(pF_des, RF_des, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
                if okLs:
                    leader.set_arm_q_smooth(qL_s, 1.3)
                if okFs:
                    follower.set_arm_q_smooth(qF_s, 1.3)
                leader.set_wheel_rates([0, 0, 0, 0])
                follower.set_wheel_rates([0, 0, 0, 0])
                step_sim('coop_lower', 1, record_trace=(i % 6 == 0), extra_diag=cdiag)
            rec.snap('14_lowered_on_place_stand', only_views=('wide_iso', 'place_wing'))

            # 6-2. 그리퍼 양쪽 대칭 개방 (0.9s)
            if args.grasp_mode == 'd6':
                for jp in ('/World/coop_d6_leader', '/World/coop_d6_follower'):
                    p_j = stage.GetPrimAtPath(jp)
                    if p_j and p_j.IsValid():
                        stage.RemovePrim(jp)
            qL_hold_low = leader.get_arm_q()
            qF_hold_low = follower.get_arm_q()
            lf_start = leader.get_finger_rad()
            ff_start = follower.get_finger_rad()
            n_rel = int(0.9 / dt)
            for i in range(n_rel):
                frac = min(1.0, (i + 1) / (0.65 / dt))
                leader.set_finger_rad(lf_start + frac * (leader.finger_open_rad - lf_start))
                follower.set_finger_rad(ff_start + frac * (follower.finger_open_rad - ff_start))
                leader.set_arm_q_smooth(qL_hold_low, 0.6)
                follower.set_arm_q_smooth(qF_hold_low, 0.6)
                leader.set_wheel_rates([0, 0, 0, 0])
                follower.set_wheel_rates([0, 0, 0, 0])
                step_sim('coop_release', 1, record_trace=(i % 6 == 0))

            # 6-3. 열린 날개 후방 개구 방향(-approach_z)으로 17cm 직선(Cartesian) 슬라이드 퇴각 -> 상공 상승 -> 주행 접힘
            pL_rel, RL_rel, _ = leader.tcp_pose_world()
            pF_rel, RF_rel, _ = follower.tcp_pose_world()
            back_ax_L = -(RL_rel @ leader.R_canon_in_tcp)[:, 2]
            back_ax_F = -(RF_rel @ follower.R_canon_in_tcp)[:, 2]
            pL_exit = pL_rel + 0.17 * back_ax_L
            pF_exit = pF_rel + 0.17 * back_ax_F
            n_exit = int(1.5 / dt)
            qL_ex = leader.get_arm_q()
            qF_ex = follower.get_arm_q()
            for i in range(n_exit):
                s_ex = min_jerk((i + 1) / float(n_exit))
                qLs, okLs = leader.solve_ik_tcp((1.0 - s_ex) * pL_rel + s_ex * pL_exit, RL_rel,
                                                warm_start=leader.get_arm_q(), base_comp=use_base_comp)
                qFs, okFs = follower.solve_ik_tcp((1.0 - s_ex) * pF_rel + s_ex * pF_exit, RF_rel,
                                                  warm_start=follower.get_arm_q(), base_comp=use_base_comp)
                if okLs:
                    qL_ex = qLs
                if okFs:
                    qF_ex = qFs
                leader.set_arm_q_smooth(qL_ex, 1.1)
                follower.set_arm_q_smooth(qF_ex, 1.1)
                leader.set_wheel_rates([0, 0, 0, 0])
                follower.set_wheel_rates([0, 0, 0, 0])
                step_sim('coop_retract_wing', 1, record_trace=(i % 6 == 0))

            pL_up = pL_exit + np.array([0.0, 0.0, 0.25])
            pF_up = pF_exit + np.array([0.0, 0.0, 0.25])
            qL_up, okLup = leader.solve_ik_tcp(pL_up, RL_rel, warm_start=leader.get_arm_q(), base_comp=use_base_comp)
            qF_up, okFup = follower.solve_ik_tcp(pF_up, RF_rel, warm_start=follower.get_arm_q(), base_comp=use_base_comp)
            if okLup and okFup:
                move_arms_to_q(qL_up, qF_up, 'coop_retract_up', max_s=2.2, speed=1.2)
            move_arms_to_q(_HIGH_OUT_L, _HIGH_OUT_F, 'coop_fold_high', max_s=2.4, speed=1.3)
            move_arms_to_q(_TRAVEL_Q, _TRAVEL_Q, 'coop_fold_travel', max_s=2.5, speed=1.4)

            # 6-4. 양 베이스 수령 거치대에서 0.55m 후진 이탈 후 1.5s 무접촉 안착 검증
            retreat_goal_L = [*(bL_dock_xy - 0.55 * v_place).tolist(), yL_dock]
            retreat_goal_F = [*(bF_dock_xy - 0.55 * v_place).tolist(), yF_dock]
            retreat_complete = drive_pair_to(
                retreat_goal_L, retreat_goal_F, 'coop_retreat_base', '15_retreat_from_place', max_s=5.0, pos_tol=0.04,
            )

            bp_settle_0, _ = world_pose(bumper_info['rb_path'])
            step_sim('place_verify', int(1.5 / dt), record_trace=True)
            rec.snap('16_place_verified', only_views=('wide_iso', 'place_wing'))

            bp_final, bq_final = world_pose(bumper_info['rb_path'])
            r_final, p_final = roll_pitch_deg(bq_final)
            yaw_final = yaw_from_quat(bq_final)
            expected_place_bumper_yaw = wrap_angle(place_yaw_rad - math.pi)
            place_xy_err_m = float(np.linalg.norm(np.asarray(bp_final[:2]) - place_xy))
            place_yaw_err_deg = abs(math.degrees(wrap_angle(yaw_final - expected_place_bumper_yaw)))
            place_settle_drift_mm = float(np.linalg.norm(np.asarray(bp_final) - np.asarray(bp_settle_0))) * 1000.0

            pv_events = {**audits['leader'].events.get('place_verify', {}), **audits['follower'].events.get('place_verify', {})}
            # PhysX 5에서 수령 거치대 위 완전 정지(drift=0.0mm) 후 14초 경과 시 강체 sleep 전환으로 place_verify 콜백이 생략되므로 안착 단계 접촉 이력과 최종 Z 높이를 함께 확인한다.
            place_touch_phases = (
                'coop_lower', 'coop_release', 'coop_retract_wing', 'coop_retract_up',
                'coop_fold_high', 'coop_fold_travel', 'coop_retreat_base', 'place_verify',
            )
            place_stand_touched = any(
                ('/World/items/fixture_place_stand/' in a or '/World/items/fixture_place_stand/' in b)
                for a_obj in audits.values()
                for ph in place_touch_phases
                for (_, a, b) in a_obj.events.get(ph, {})
            )
            on_stand_z_ok = abs(float(bp_final[2]) - float(bp_rest_stand[2])) < 0.045
            place_stand_supported = bool(place_stand_touched and on_stand_z_ok)
            still_touching_robot = any(
                cat in ('grasp_contact', 'robot_item')
                for (cat, _, _) in pv_events
            )
            robot_collision_any = any(
                cat in ('self', 'robot_robot', 'robot_item', 'robot_environment')
                for a_obj in audits.values()
                for pairs in a_obj.events.values()
                for (cat, _, _) in pairs
            )
            upright_ok = (abs(r_final) < 5.0) and (abs(p_final) < 6.0)
            placed_ok = (
                transport_ok
                and retreat_complete
                and place_stand_supported
                and (not still_touching_robot)
                and (not robot_collision_any)
                and on_stand_z_ok
                and upright_ok
                and (place_xy_err_m < 0.14)
                and (place_yaw_err_deg < 8.0)
                and (place_settle_drift_mm < 8.0)
            )
            result['place_metrics'] = {
                'both_bases_retreated': retreat_complete,
                'place_stand_supported': place_stand_supported,
                'released_untouched_by_robots': (not still_touching_robot),
                'zero_robot_collisions_all_phases': (not robot_collision_any),
                'bumper_final_xyz_m': np.round(bp_final, 4).tolist(),
                'bumper_final_yaw_deg': round(math.degrees(yaw_final), 2),
                'expected_place_bumper_yaw_deg': round(math.degrees(expected_place_bumper_yaw), 2),
                'place_xy_err_mm': round(place_xy_err_m * 1000.0, 2),
                'place_yaw_err_deg': round(place_yaw_err_deg, 2),
                'final_z_diff_vs_pickup_stand_mm': round((float(bp_final[2]) - float(bp_rest_stand[2])) * 1000.0, 2),
                'final_roll_deg': round(r_final, 2),
                'final_pitch_deg': round(p_final, 2),
                'settle_drift_1p5s_mm': round(place_settle_drift_mm, 2),
                'placed_ok': placed_ok,
            }
            all_ok = bool(lifted_ok and transport_ok and placed_ok)
            result['verdict'] = 'PASS' if all_ok else 'FAIL'
            result['reason'] = (
                'ok' if all_ok
                else (
                    f'transport={transport_ok},retreated={retreat_complete},supported={place_stand_supported},released={not still_touching_robot},'
                    f'no_coll={not robot_collision_any},xy_err={place_xy_err_m*100:.1f}cm,yaw_err={place_yaw_err_deg:.1f}deg,'
                    f'z_ok={on_stand_z_ok},upright={upright_ok},drift={place_settle_drift_mm:.1f}mm'
                )
            )
            log(
                f'최종 결과: {result["verdict"]} ({result["reason"]}) | '
                f'place_xy_err={place_xy_err_m*100:.1f}cm, yaw_err={place_yaw_err_deg:.2f}deg | '
                f'final_z={bp_final[2]:.3f}m, roll={r_final:.2f}deg, pitch={p_final:.2f}deg, drift={place_settle_drift_mm:.2f}mm'
            )
        else:
            result['verdict'] = 'PASS' if lifted_ok else 'FAIL'
            result['reason'] = 'ok'
            log(f'최종 결과(pick_lift): {result["verdict"]}')

    except (Exception, KeyboardInterrupt) as exc:
        mark_failure(result, f'exception:{type(exc).__name__}:{exc}')
        traceback.print_exc()
    finally:
        stop_wheels(result, leader, follower)
        # 접촉 감사 요약
        result['collision_audit'] = {}
        for name, a in audits.items():
            s = a.summary()
            jaw_linkage_events = sum(
                r['events'] for r in s['contacts'] if r['category'] == 'jaw_linkage_grasp_contact'
            )
            result['collision_audit'][name] = {
                'unexpected_count': len(s['unexpected']),
                'unexpected_sample': s['unexpected'][:10],
                'jaw_linkage_contacts_during_grasp': jaw_linkage_events,
                'callback_errors': s['callback_errors'],
            }
        result['sim_seconds'] = round(sim_t, 3)
        result['wall_seconds'] = round(time.monotonic() - t_wall_start, 2)

        # CSV / GIF 저장
        if trace_rows:
            with open(os.path.join(args.out, 'trace.csv'), 'w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=list(trace_rows[0].keys()))
                w.writeheader()
                w.writerows(trace_rows)

        make_gif(FRAMES_DIR, 'wide_iso', os.path.join(args.out, 'coop_wide_iso.gif'), duration_ms=480)
        make_gif(FRAMES_DIR, 'rear_wing', os.path.join(args.out, 'coop_rear_wing.gif'), duration_ms=480)
        make_gif(FRAMES_DIR, 'place_wing', os.path.join(args.out, 'coop_place_wing.gif'), duration_ms=480)

    if result['verdict'] == 'PASS' and not args.headless and args.gui_hold_seconds > 0:
        t_hold_end = time.monotonic() + args.gui_hold_seconds
        while simulation_app.is_running() and time.monotonic() < t_hold_end:
            simulation_app.update()


def stop_wheels(result, *robots):
    stopped = {}
    for robot in robots:
        try:
            robot.set_wheel_rates([0, 0, 0, 0])
        except Exception:
            stopped[robot.name] = False
            traceback.print_exc()
        else:
            stopped[robot.name] = True
    result['wheel_zero_targets_sent'] = stopped
    if not all(stopped.values()):
        mark_failure(result, 'wheel_zero_target_failed')


def mark_failure(result, reason):
    if result['verdict'] != 'FAIL':
        result.update(verdict='FAIL', reason=reason)
    log(f'실행 중단: {reason}')


def write_result(path, result):
    # Publish only a complete JSON document, including on reused output paths.
    with tempfile.NamedTemporaryFile(
        mode='w', dir=path.parent, encoding='utf-8', delete=False,
    ) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(result, stream, indent=2, ensure_ascii=False)
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def interrupt_run(signum, _frame):
    raise InterruptedError(f'received signal {signum}')


def main():
    global args, FRAMES_DIR, t_wall_start
    # Resolve the destination before validating the rest of the CLI so a
    # rejected command can still invalidate any old result at that destination.
    output_parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    output_parser.add_argument('--out', default=ap.get_default('out'))
    result_path = None
    result = {'verdict': 'RUNNING', 'reason': '', 'run_id': os.environ.get('COOP_RUN_ID')}
    code = 1
    try:
        if os.environ.get('COOP_RUN_OUT'):
            out = os.environ['COOP_RUN_OUT']
        else:
            out = output_parser.parse_known_args()[0].out
        result_path = Path(out) / 'result.json'
        result_path.parent.mkdir(parents=True, exist_ok=True)
        result_path.unlink(missing_ok=True)

        args = ap.parse_args()
        args.out = out
        result['args'] = vars(args)
        for name, value in vars(args).items():
            values = value if isinstance(value, list) else (value,)
            if any(isinstance(v, float) and not math.isfinite(v) for v in values):
                ap.error(f'--{name.replace("_", "-")} requires finite values')
        if args.final_approach_seconds < 0:
            ap.error('--final-approach-seconds must be nonnegative')
        if args.timeout <= 0:
            ap.error('--timeout must be positive')

        signal.signal(signal.SIGTERM, interrupt_run)
        FRAMES_DIR = os.path.join(args.out, 'frames')
        os.makedirs(FRAMES_DIR, exist_ok=True)
        with ExitStack() as resources:
            initialize_simulation()
            t_wall_start = time.monotonic()
            run_demo(result, resources)
    except SystemExit as exc:
        code = exc.code if isinstance(exc.code, int) and exc.code != 0 else 2
        mark_failure(result, f'argument_processing_exit:{exc.code}')
    except (Exception, KeyboardInterrupt) as exc:
        mark_failure(result, f'exception:{type(exc).__name__}:{exc}')
        traceback.print_exc()
    finally:
        if simulation_app is not None:
            try:
                simulation_app.close()
            except (Exception, KeyboardInterrupt, SystemExit) as exc:
                mark_failure(result, f'kit_close_failed:{exc}')
                traceback.print_exc()

    if result['verdict'] == 'RUNNING':
        mark_failure(result, 'missing_verdict')
    if result_path is not None:
        try:
            write_result(result_path, result)
        except Exception:
            traceback.print_exc()
            return 1
    return 0 if result['verdict'] == 'PASS' else code


simulation_app = None

if __name__ == '__main__':
    exit_code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    if simulation_app is not None:
        os._exit(exit_code)
    sys.exit(exit_code)
