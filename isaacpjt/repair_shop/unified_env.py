"""통합 테스트용 통일 환경 · 로봇 공용 하드웨어 · 공구 테이블 물체 · 범퍼 픽업/수령 거치대 조립 모듈.

원본 팀 USD(assets/environment_setting_robot1_nav_05.usd)는 절대 직접 수정하지 않는다.
1. ensure_front_arm_usd():
   원본 USD로부터 공식 그리퍼 게인(_gripper_official.usd) 및 팔 전방 배치+손목 D455(_front_arm.usd) 사본을 자동 준비한다.
2. setup_unified_scene(stage, cfg):
   - 모든 활성 로봇(robot1~4)에 동일한 런타임 하드웨어 조립:
     UR10e 받침대 라이저(+0.25m), 2F-140 테이퍼 고무패드(2->5mm), mimic 보강(25000/0.7),
     공식 팔/그리퍼 force drive, 차체 상판 베이스 트레이(/World/items/place_tray_<robotN>)
   - 긴 테이블 공구함(/World/ToolTable, 상판 z=0.45m) 기존 더미 블록(Tool0~2) 비활성화 후
     설정으로 선택한 공구 또는 공구상자 세트 배치
   - 지정 픽업 구역(LargeWarehouse~PartsRack 사이 코너: [-13.20, 9.40], yaw=90°)에
     범퍼 픽업 거치대(/World/items/fixture_bumper_stand) + 전방 범퍼 1개(/World/coop_bumper) 배치
   - 차량 리프트 개수(lift_1, lift_2)만큼 작업자 초록 트레이(Tray1, Tray2) 옆에
     범퍼 수령 거치대(/World/items/fixture_place_stand_lift_1, _lift_2) 배치
3. verify_unified_stage(stage, cfg):
   Isaac Sim GPU 없이도 OpenUSD(pxr)만으로 모든 하드웨어 부착·물체 지지 높이·통로 무충돌 여유를 검증한다.
"""
import math
import os
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
try:
    from pxr import PhysxSchema
except ImportError:
    PhysxSchema = None

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
COOP_DIR = HERE / 'coop'
TOOLS_DIR = HERE / 'tools'
for _p in (str(HERE), str(COOP_DIR), str(TOOLS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import robot_hardware  # noqa: E402
from shop_config import asset_path, load_common, robot_model, toolbox_slots, with_asset  # noqa: E402

SEG13_ASSET_DIR = Path(
    os.path.expanduser(os.environ.get('COBOT3_SEG13_ASSET', '~/3rd_project_ws/data/seg13/src/asset'))
)

OFFICIAL_ARM_DRIVES = {
    'ur_shoulder_pan_joint': (17226.220703125, 0.5742073655128479, 330.0),
    'ur_shoulder_lift_joint': (21281.20703125, 0.7093734741210938, 330.0),
    'ur_elbow_joint': (471094.78125, 15.70315933227539, 150.0),
    'ur_wrist_1_joint': (182618.796875, 6.0872931480407715, 56.0),
    'ur_wrist_2_joint': (4802.0947265625, 0.16006982326507568, 56.0),
    'ur_wrist_3_joint': (238.061279296875, 0.007935375906527042, 56.0),
}

# 60Hz(dt=1/60s)에서는 240Hz 기준 과강성·저감쇠(elbow 471k, wrist_1 182k, ζ=0.005)가
# maxForce(56 N·m) bang-bang 포화 진동과 하강 중 역방향 손목 튕김을 일으키므로 (60/240)^2 스케일 및 감쇠를 적용한다.
OFFICIAL_ARM_DRIVES_60HZ = {
    'ur_shoulder_pan_joint': (17226.220703125, 45.0, 330.0),
    'ur_shoulder_lift_joint': (21281.20703125, 55.0, 330.0),
    'ur_elbow_joint': (29443.423828125, 40.0, 150.0),
    'ur_wrist_1_joint': (11413.6748046875, 18.0, 56.0),
    'ur_wrist_2_joint': (4802.0947265625, 12.0, 56.0),
    'ur_wrist_3_joint': (1200.0, 4.0, 56.0),
}

INITIAL_HOME_DEG = (0.0, -95.0, 130.0, 55.0, 90.0, 0.0)


def stage_world_pose(stage: Usd.Stage, path: str) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """OpenUSD(pxr) 전용 월드 포즈 조회 (pos xyz, quat wxyz)."""
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return None
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    q = m.ExtractRotationQuat()
    im = q.GetImaginary()
    return (
        np.array([float(t[0]), float(t[1]), float(t[2])], dtype=float),
        np.array([float(q.GetReal()), float(im[0]), float(im[1]), float(im[2])], dtype=float),
    )


def quat_to_rotm_wxyz(q: np.ndarray) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def ensure_front_arm_usd(base_usd_path: str, arm_forward: float = 0.25, *, versioned=False) -> str:
    """원본 USD를 수정하지 않고 공식 그리퍼 게인 + 팔 전방 장착(+0.25m) + 손목 D455 사본을 보장한다."""
    src = Path(base_usd_path).resolve()
    if not src.is_file():
        raise FileNotFoundError(f'원본 장면 USD가 없습니다: {src}')
    if src.name.endswith('_front_arm.usd'):
        return str(src)

    stem = src.stem
    if versioned and not stem.endswith('_gripper_official'):
        import hashlib

        revision = hashlib.sha256(src.read_bytes() + str(arm_forward).encode()).hexdigest()[:12]
        stem = f'{stem}_derived_{revision}'
    if stem.endswith('_gripper_official'):
        official_usd = src
        base_stem = stem[: -len('_gripper_official')]
    else:
        base_stem = stem
        official_usd = src.with_name(f'{base_stem}_gripper_official.usd')

    front_usd = src.with_name(f'{base_stem}_front_arm.usd')
    if front_usd.is_file():
        return str(front_usd)

    import make_gripper_gain_usd
    import make_robot_layout_usd

    if not official_usd.is_file():
        make_gripper_gain_usd.make_copy(str(src), str(official_usd), profile='official')
        print(f'[unified_env] 공식 그리퍼 게인 USD 생성: {official_usd}', flush=True)

    make_robot_layout_usd.make_copy(str(official_usd), str(front_usd), float(arm_forward))
    errs, _ = make_robot_layout_usd.check(str(official_usd), str(front_usd), float(arm_forward))
    if errs:
        raise RuntimeError(f'전방 팔 USD 검증 실패: {errs}')
    print(f'[unified_env] 전방 팔 + 손목 D455 USD 생성 완료: {front_usd}', flush=True)
    return str(front_usd)


def condition_mecanum_base_60hz(stage: Usd.Stage, robot_prim: str, physics_hz: float = 60.0):
    """60Hz 물리 주기에서 Ridgeback 48개 경량(70g) 메카넘 롤러의 관성비(71만:1)·접촉여유(2mm)·앞차축 유격(±5°)으로 인한 주행 덜컹거림을 완화한다."""
    if float(physics_hz) > 90.0:
        return
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        ch = stage.GetPrimAtPath(f'{robot_prim}/chassis_link')
        if ch and ch.IsValid():
            ap_pos = ch.GetAttribute('physxArticulation:solverPositionIterationCount')
            ap_vel = ch.GetAttribute('physxArticulation:solverVelocityIterationCount')
            if ap_pos and ap_pos.IsValid():
                ap_pos.Set(64)
            if ap_vel and ap_vel.IsValid():
                ap_vel.Set(8)
        rk = stage.GetPrimAtPath(f'{robot_prim}/joints/front_rocker')
        if rk and rk.IsValid():
            for attr_nm, val in (
                ('physics:lowerLimit', -0.05),
                ('physics:upperLimit', 0.05),
                ('drive:angular:physics:stiffness', 5000.0),
                ('drive:angular:physics:damping', 500.0),
            ):
                at = rk.GetAttribute(attr_nm)
                if at and at.IsValid():
                    at.Set(float(val))
        rollers = stage.GetPrimAtPath(f'{robot_prim}/Rollers')
        if rollers and rollers.IsValid():
            for rbody in rollers.GetChildren():
                if rbody.HasAPI(UsdPhysics.MassAPI):
                    m_at = rbody.GetAttribute('physics:mass')
                    i_at = rbody.GetAttribute('physics:diagonalInertia')
                    if m_at and m_at.IsValid():
                        m_at.Set(0.55)
                    if i_at and i_at.IsValid():
                        i_at.Set(Gf.Vec3f(0.0006, 0.0008, 0.0008))
                mesh_col = stage.GetPrimAtPath(f'{rbody.GetPath()}/Collider')
                if mesh_col and mesh_col.IsValid():
                    co = mesh_col.GetAttribute('physxCollision:contactOffset')
                    if co and co.IsValid():
                        co.Set(0.012)


def configure_robot_drives(
    stage: Usd.Stage,
    robot_prim: str,
    finger_stiff: float = 1500.0,
    finger_damp: float = 12.0,
    finger_max_f: float = 55.0,
    physics_hz: float = 60.0,
):
    """UR10e 공식 팔 게인(60Hz 감쇠 보정 지원), 초기 홈 관절 상태(start_home), 2F-140 force drive를 세션 레이어에 적용한다."""
    arm_drives = OFFICIAL_ARM_DRIVES_60HZ if float(physics_hz) <= 90.0 else OFFICIAL_ARM_DRIVES
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for (jname, (stiff, damp, max_f)), home_deg in zip(arm_drives.items(), INITIAL_HOME_DEG):
            jp = stage.GetPrimAtPath(f'{robot_prim}/joints/{jname}')
            if jp and jp.IsValid():
                d = UsdPhysics.DriveAPI.Apply(jp, 'angular')
                d.CreateTypeAttr().Set('force')
                d.CreateStiffnessAttr().Set(float(stiff))
                d.CreateDampingAttr().Set(float(damp))
                d.CreateMaxForceAttr().Set(float(max_f))
                d.CreateTargetPositionAttr().Set(float(home_deg))
                if PhysxSchema is not None:
                    js = PhysxSchema.JointStateAPI.Apply(jp, 'angular')
                    js.CreatePositionAttr().Set(float(home_deg))
                    js.CreateVelocityAttr().Set(0.0)
        fp = stage.GetPrimAtPath(f'{robot_prim}/joints/gripper_finger_joint')
        if fp and fp.IsValid():
            d = UsdPhysics.DriveAPI.Apply(fp, 'angular')
            d.CreateTypeAttr().Set('force')
            d.CreateStiffnessAttr().Set(float(finger_stiff))
            d.CreateDampingAttr().Set(float(finger_damp))
            d.CreateMaxForceAttr().Set(float(finger_max_f))


def build_robot_base_tray(
    stage: Usd.Stage,
    robot_prim: str,
    robot_name: str,
    center_base_xy: Tuple[float, float] = (-0.20, 0.0),
    outer_size_wl: Tuple[float, float] = (0.40, 0.52),
    wall_t: float = 0.008,
    plate_t: float = 0.008,
    rim_h: float = 0.035,
    gap_z: float = 0.002,
    mass_kg: float = 1.0,
) -> dict:
    """각 로봇 chassis_link 직속 자식 콜라이더로 차체 뒤쪽 상판(-0.20, 0.0)에 베이스 트레이를 일체형 장착한다."""
    bpath = f'{robot_prim}/chassis_link'
    if not stage.GetPrimAtPath(bpath).IsValid():
        bpath = f'{robot_prim}/base_link'
    base_pose = stage_world_pose(stage, bpath)
    if base_pose is None:
        raise RuntimeError(f'{robot_prim}: chassis_link/base_link 를 찾을 수 없습니다')
    base_p, base_q = base_pose
    Rb = quat_to_rotm_wxyz(base_q)

    bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    top_prim = stage.GetPrimAtPath(f'{robot_prim}/top_link')
    if top_prim and top_prim.IsValid():
        rng = bbc.ComputeWorldBound(top_prim).ComputeAlignedRange()
        lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        top_z_base = float(((corners - base_p) @ Rb)[:, 2].max())
    else:
        top_z_base = 0.275

    z0_b = top_z_base + float(gap_z)
    tray_path = f'{bpath}/place_tray'
    W, L = float(outer_size_wl[0]), float(outer_size_wl[1])

    with Usd.EditContext(stage, stage.GetRootLayer()):
        tray = UsdGeom.Xform.Define(stage, tray_path)
        xf = UsdGeom.Xformable(tray.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(float(center_base_xy[0]), float(center_base_xy[1]), float(z0_b)))

        parts = {
            'plate': ((0.0, 0.0, plate_t / 2.0), (W, L, plate_t)),
            'rim_f': ((W / 2.0 - wall_t / 2.0, 0.0, plate_t + rim_h / 2.0), (wall_t, L, rim_h)),
            'rim_b': ((-W / 2.0 + wall_t / 2.0, 0.0, plate_t + rim_h / 2.0), (wall_t, L, rim_h)),
            'rim_l': ((0.0, L / 2.0 - wall_t / 2.0, plate_t + rim_h / 2.0), (W - 2.0 * wall_t, wall_t, rim_h)),
            'rim_r': ((0.0, -L / 2.0 + wall_t / 2.0, plate_t + rim_h / 2.0), (W - 2.0 * wall_t, wall_t, rim_h)),
        }
        for nm, (c, sz) in parts.items():
            cube = UsdGeom.Cube.Define(stage, f'{tray_path}/{nm}')
            cube.CreateSizeAttr(1.0)
            cube.CreateDisplayColorAttr([Gf.Vec3f(0.24, 0.36, 0.52)])
            cx = UsdGeom.Xformable(cube.GetPrim())
            cx.ClearXformOpOrder()
            cx.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
            cx.AddScaleOp().Set(Gf.Vec3f(*map(float, sz)))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            tmat_path = '/World/items/stand_physics_material'
            if not stage.GetPrimAtPath(tmat_path).IsValid():
                tmat = UsdShade.Material.Define(stage, tmat_path)
                tpm = UsdPhysics.MaterialAPI.Apply(tmat.GetPrim())
                tpm.CreateStaticFrictionAttr().Set(1.05)
                tpm.CreateDynamicFrictionAttr().Set(0.95)
            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
                UsdShade.Material(stage.GetPrimAtPath(tmat_path)),
                UsdShade.Tokens.strongerThanDescendants,
                'physics',
            )

    org_w = base_p + Rb @ np.array([float(center_base_xy[0]), float(center_base_xy[1]), z0_b], dtype=float)
    return {
        'tray_prim': tray_path,
        'parent_body': bpath,
        'center_base_xy': list(center_base_xy),
        'outer_size_m': [W, L],
        'floor_top_world_z': round(float(org_w[2] + plate_t), 4),
    }


def _add_static_box(
    stage: Usd.Stage,
    path: str,
    center: Tuple[float, float, float],
    size: Tuple[float, float, float],
    yaw_rad: float = 0.0,
    color: Tuple[float, float, float] = (0.20, 0.23, 0.28),
    mu: float = 0.95,
    mat_path: str = '/World/items/stand_physics_material',
):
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

    if not stage.GetPrimAtPath(mat_path).IsValid():
        mat = UsdShade.Material.Define(stage, mat_path)
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr().Set(float(mu))
        pm.CreateDynamicFrictionAttr().Set(float(0.85 * mu))
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
        UsdShade.Material(stage.GetPrimAtPath(mat_path)),
        UsdShade.Tokens.strongerThanDescendants,
        'physics',
    )
    return cube


def build_pickup_bumper_stand(
    stage: Usd.Stage,
    prim_root: str,
    stand_xy: Tuple[float, float],
    stand_z: float = 0.25,
    post_spacing: float = 0.76,
    post_w: float = 0.08,
    saddle_depth: float = 0.50,
    lip_h: float = 0.015,
    station_yaw_deg: float = 90.0,
) -> dict:
    """범퍼 픽업용 H-프레임 2점 안장 거치대 생성."""
    station_yaw_rad = math.radians(float(station_yaw_deg))
    center_xy = np.asarray(stand_xy, dtype=float)[:2]
    v_st = np.array([math.cos(station_yaw_rad), math.sin(station_yaw_rad)], dtype=float)
    u_st = np.array([math.sin(station_yaw_rad), -math.cos(station_yaw_rad)], dtype=float)
    rot_yaw = station_yaw_rad - math.pi / 2.0

    UsdGeom.Xform.Define(stage, '/World/items')
    UsdGeom.Xform.Define(stage, prim_root)
    _add_static_box(
        stage, f'{prim_root}/base_crossbar',
        (center_xy[0], center_xy[1], 0.01), (post_spacing + 0.14, 0.06, 0.02), yaw_rad=rot_yaw,
    )
    for side, su in (('L', -post_spacing / 2.0), ('R', post_spacing / 2.0)):
        p_post = center_xy + su * u_st
        _add_static_box(
            stage, f'{prim_root}/foot_{side}',
            (p_post[0], p_post[1], 0.01), (0.08, 0.42, 0.02), yaw_rad=rot_yaw,
        )
        col_h = max(0.05, stand_z - 0.035)
        _add_static_box(
            stage, f'{prim_root}/post_{side}',
            (p_post[0], p_post[1], 0.02 + col_h / 2.0), (post_w, 0.08, col_h), yaw_rad=rot_yaw,
        )
        _add_static_box(
            stage, f'{prim_root}/saddle_{side}',
            (p_post[0], p_post[1], stand_z - 0.0075),
            (post_w + 0.04, saddle_depth, 0.015), yaw_rad=rot_yaw, color=(0.12, 0.14, 0.18),
        )
        for tag, dv in (('front', -saddle_depth / 2.0 + 0.01), ('back', saddle_depth / 2.0 - 0.01)):
            p_lip = p_post + dv * v_st
            _add_static_box(
                stage, f'{prim_root}/lip_{side}_{tag}',
                (p_lip[0], p_lip[1], stand_z + lip_h / 2.0),
                (post_w + 0.04, 0.02, lip_h), yaw_rad=rot_yaw, color=(0.75, 0.22, 0.18),
            )
        p_br = p_post + (saddle_depth / 2.0 - 0.01) * v_st
        _add_static_box(
            stage, f'{prim_root}/backrest_{side}',
            (p_br[0], p_br[1], stand_z + 0.06),
            (0.05, 0.02, 0.12), yaw_rad=rot_yaw, color=(0.30, 0.34, 0.40),
        )
    return {
        'prim': prim_root,
        'xy': [float(center_xy[0]), float(center_xy[1])],
        'top_z': float(stand_z),
        'station_yaw_deg': float(station_yaw_deg),
    }


def build_receiving_bumper_stand(
    stage: Usd.Stage,
    prim_root: str,
    stand_xy: Tuple[float, float],
    stand_z: float = 0.25,
    post_spacing: float = 0.76,
    post_w: float = 0.08,
    saddle_w: float = 0.20,
    saddle_depth: float = 0.62,
    lip_h: float = 0.016,
    station_yaw_deg: float = 90.0,
) -> dict:
    """정비구역 작업자 트레이 옆 범퍼 수령 거치대(리프트별 1개씩 생성 가능)."""
    station_yaw_rad = math.radians(float(station_yaw_deg))
    center_xy = np.asarray(stand_xy, dtype=float)[:2]
    v_st = np.array([math.cos(station_yaw_rad), math.sin(station_yaw_rad)], dtype=float)
    u_st = np.array([math.sin(station_yaw_rad), -math.cos(station_yaw_rad)], dtype=float)
    rot_yaw = station_yaw_rad - math.pi / 2.0

    UsdGeom.Xform.Define(stage, '/World/items')
    UsdGeom.Xform.Define(stage, prim_root)
    _add_static_box(
        stage, f'{prim_root}/base_crossbar',
        (center_xy[0], center_xy[1], 0.01), (post_spacing + 0.18, 0.07, 0.02),
        yaw_rad=rot_yaw, color=(0.18, 0.28, 0.34), mu=1.05,
    )
    for side, su in (('L', -post_spacing / 2.0), ('R', post_spacing / 2.0)):
        p_post = center_xy + su * u_st
        _add_static_box(
            stage, f'{prim_root}/foot_{side}',
            (p_post[0], p_post[1], 0.01), (0.10, 0.54, 0.02),
            yaw_rad=rot_yaw, color=(0.18, 0.28, 0.34), mu=1.05,
        )
        col_h = max(0.05, stand_z - 0.035)
        _add_static_box(
            stage, f'{prim_root}/post_{side}',
            (p_post[0], p_post[1], 0.02 + col_h / 2.0), (post_w, 0.10, col_h),
            yaw_rad=rot_yaw, color=(0.20, 0.32, 0.38), mu=1.05,
        )
        _add_static_box(
            stage, f'{prim_root}/saddle_{side}',
            (p_post[0], p_post[1], stand_z - 0.0075),
            (saddle_w, saddle_depth, 0.015),
            yaw_rad=rot_yaw, color=(0.12, 0.42, 0.46), mu=1.10,
        )
        for tag, dv in (('front', -saddle_depth / 2.0 + 0.012), ('back', saddle_depth / 2.0 - 0.012)):
            p_lip = p_post + dv * v_st
            _add_static_box(
                stage, f'{prim_root}/lip_{side}_{tag}',
                (p_lip[0], p_lip[1], stand_z + lip_h / 2.0),
                (saddle_w, 0.024, lip_h),
                yaw_rad=rot_yaw, color=(0.88, 0.56, 0.14), mu=1.10,
            )
    return {
        'prim': prim_root,
        'xy': [float(center_xy[0]), float(center_xy[1])],
        'top_z': float(stand_z),
        'station_yaw_deg': float(station_yaw_deg),
    }


def _rebind_sonata_materials(stage: Usd.Stage, asset_prim: Usd.Prim, fpath: str, sonata_usda: str) -> int:
    if not os.path.isfile(sonata_usda):
        return 0
    if not stage.GetPrimAtPath('/World/SonataLooks').IsValid():
        looks = stage.DefinePrim('/World/SonataLooks')
        looks.GetReferences().AddReference(sonata_usda, '/Sonata/Looks')
    prefix = '/World/Sonata_Maintenance_V5/Looks/'
    layer = Sdf.Layer.FindOrOpen(fpath)
    if layer is None:
        return 0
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


def _resolve_asset_path(usd_spec: str) -> Optional[Path]:
    if not usd_spec:
        return None
    raw = os.path.expanduser(os.path.expandvars(usd_spec))
    p = Path(raw)
    if p.is_file():
        return p.resolve()
    for base in (HERE, SEG13_ASSET_DIR):
        cand = (base / raw).resolve()
        if cand.is_file():
            return cand
    return None



def _aruco_texture(marker_id: int, size_m: float, label_m: float, px: int = 480) -> str:
    """ArUco DICT_4X4_50 라벨 PNG (흰 여백 포함). 생성 파일은 임시 폴더 (git 비대상)."""
    import tempfile
    import cv2
    d = Path(tempfile.gettempdir()) / 'coop_markers'
    d.mkdir(parents=True, exist_ok=True)
    f = d / f'aruco4x4_{marker_id}_{int(size_m * 1000)}_{int(label_m * 1000)}.png'
    if not f.exists():
        sys.path.insert(0, str(Path(__file__).resolve().parent / 'coop'))
        from marker_perception import aruco_marker_image
        m = int(round(px * size_m / label_m))
        img = aruco_marker_image(marker_id, m)
        pad = (px - m) // 2
        img = cv2.copyMakeBorder(img, pad, px - m - pad, pad, px - m - pad, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(str(f), img)
    return str(f)


def _add_marker_label(stage, path, pa, pb, x_c, neck_zc, sheet_t, marker_id, size_m, label_m, x_label):
    """판 윗면(pa→pb 구간)에 마커 라벨 사각 메시를 붙이고, 루트 좌표 기준 라벨 중심·법선·목 중심 오프셋을 돌려준다.
    라벨 이미지 열(+u) = 범퍼 긴 축 +y, 이미지 행(+v, 아래) = 판 경사 앞 방향(+x 쪽)."""
    (xa, za), (xb, zb) = pa, pb
    ang = math.atan2(za - zb, xb - xa)
    sdir = (math.cos(ang), -math.sin(ang))            # 판을 따라 앞(+x)·아래 방향
    ndir = (math.sin(ang), math.cos(ang))             # 판 바깥 법선
    t = (x_label - xa) / max(xb - xa, 1e-6)
    cx = xa + t * (xb - xa) + ndir[0] * (sheet_t + 0.0006)
    cz = za + t * (zb - za) + ndir[1] * (sheet_t + 0.0006)
    h = 0.5 * label_m
    pts = []
    for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):         # 이미지 TL, TR, BR, BL
        x = cx + sv * h * sdir[0]
        z = cz + sv * h * sdir[1]
        pts.append(Gf.Vec3f(float(x - x_c), float(su * h), float(z - neck_zc)))
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 3, 2, 1])               # 바깥(+법선) 방향이 앞면
    mesh.CreateDoubleSidedAttr(False)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    st.Set([Gf.Vec2f(0, 1), Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1)])
    tex = _aruco_texture(marker_id, size_m, label_m)
    mpath = f'/World/items/handle_marker_{marker_id}'
    mat = UsdShade.Material.Define(stage, mpath)
    sh = UsdShade.Shader.Define(stage, f'{mpath}/Shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.7)
    sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
    rd = UsdShade.Shader.Define(stage, f'{mpath}/st')
    rd.CreateIdAttr('UsdPrimvarReader_float2')
    rd.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tx = UsdShade.Shader.Define(stage, f'{mpath}/tex')
    tx.CreateIdAttr('UsdUVTexture')
    tx.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex)
    tx.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
    tx.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), 'result')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), 'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    UsdGeom.Gprim(mesh).CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.9, 0.9)])
    return {'center_root': [float(cx), float(cz)], 'normal_root_xz': [float(ndir[0]), float(ndir[1])],
            'neck_root_xz': [float(x_c), float(neck_zc)], 'size_m': size_m, 'texture': tex}


def attach_bumper_transport_handles(stage: Usd.Stage, root_path: str, rb_path: str, hcfg: dict) -> dict:
    """범퍼 윗 테두리에 작업자가 탈부착하는 운반용 손잡이 러그(lifting lug clamp) 2개를 붙인다.

    - 클램프 받침이 범퍼 윗 테두리를 물고, 그 위에 목(neck) + 머리(head) 버섯형 러그가 선다.
    - 2F-140 이 위에서 내려와 목을 앞뒤(범퍼 두께 방향)로 집는다: 닫힘축이 두 손을 잇는 선(범퍼 긴 축)과 직각이라
      범퍼가 그립 축 둘레로 숙여지려는 회전을 패드 두 면이 지렛대로 막고, 무게는 머리가 패드 위에 걸려 받친다.
    - 러그 위치는 범퍼 무게중심과 같은 앞뒤 위치(x)에 둬서 두 손 연결선이 무게중심 바로 위를 지나게 한다.
    - 범퍼와 같은 강체의 자식 충돌체로 붙인다 (실제로는 작업자가 클램프 나사로 고정·해제하는 부착물).
    좌표는 Front_Bumper.usd 루트 기준 (x: 앞면 방향, y: 긴 축, z: 위).
    """
    root = stage.GetPrimAtPath(root_path)
    rb = stage.GetPrimAtPath(rb_path)
    if not root.IsValid() or not rb.IsValid():
        return {}
    xc = UsdGeom.XformCache()
    M_root = xc.GetLocalToWorldTransform(root)
    M_rb = xc.GetLocalToWorldTransform(rb)
    M_root_in_rb = M_root * M_rb.GetInverse()      # USD 행벡터 규약: p_rb = p_root * M_root * M_rb^-1

    x_c = float(hcfg.get('x_m', 0.098))
    y_abs = float(hcfg.get('y_abs_m', 0.60))
    base_z0, base_z1 = float(hcfg.get('base_z0_m', 0.300)), float(hcfg.get('base_z1_m', 0.335))
    neck_t, neck_h = float(hcfg.get('neck_thick_m', 0.035)), float(hcfg.get('neck_h_m', 0.070))
    head_t, head_h = float(hcfg.get('head_thick_m', 0.065)), float(hcfg.get('head_h_m', 0.025))
    width = float(hcfg.get('width_m', 0.080))
    neck_zc = base_z1 + 0.5 * neck_h

    mat_path = '/World/items/handle_physics_material'
    if not stage.GetPrimAtPath(mat_path).IsValid():
        UsdGeom.Xform.Define(stage, '/World/items')
        mat = UsdShade.Material.Define(stage, mat_path)
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr().Set(1.0)
        pm.CreateDynamicFrictionAttr().Set(0.9)

    looks = {}
    for mk, (rgb, metal, rough) in {'satin': ((0.045, 0.048, 0.055), 0.55, 0.38),
                                    'chrome': ((0.86, 0.87, 0.89), 1.0, 0.12)}.items():
        mpath = f'/World/items/handle_look_{mk}'
        mat = UsdShade.Material.Define(stage, mpath)
        sh = UsdShade.Shader.Define(stage, f'{mpath}/Shader')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(float(metal))
        sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(float(rough))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
        looks[mk] = (mat, rgb)

    def _finish(prim, mk, collide):
        mat, rgb = looks[mk]
        UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
        if collide:
            UsdPhysics.CollisionAPI.Apply(prim)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                UsdShade.Material(stage.GetPrimAtPath(mat_path)), UsdShade.Tokens.strongerThanDescendants, 'physics')

    out = {}
    for side, sgn in (('neg', -1.0), ('pos', +1.0)):
        hpath = f'{rb_path}/TransportHandle_{side}'
        hx = UsdGeom.Xform.Define(stage, hpath)
        T = Gf.Matrix4d().SetTranslate(Gf.Vec3d(x_c, sgn * y_abs, neck_zc))
        hx.ClearXformOpOrder()
        hx.AddTransformOp().Set(T * M_root_in_rb)      # 러그 원점 = 목 중심, 축 = 범퍼 루트 축
        hx.GetPrim().SetCustomDataByKey('coop:attachment', 'detachable_transport_handle')
        # 디자인: 범퍼 그릴·트림과 같은 차콜 새틴 금속 마운트가 윗 테두리를 따라 낮게 붙고(볼트 2개, 범퍼 크롬 띠와 같은 크롬),
        # 그 위에 얇은 핀 + 둥근 T 바(가로 원기둥)가 선다. 그리퍼는 핀(목)을 범퍼 두께 방향으로 집고, T 바가 패드 위에 걸린다.
        bar_r = float(hcfg.get('bar_radius_m', 0.0325))
        bar_zc = 0.5 * neck_h + float(hcfg.get('bar_rise_m', 0.028))     # 목 위 끝에서 T 바 중심까지
        pz = lambda z: z - neck_zc                                        # 루트 z → 러그 로컬 z
        # 범퍼 윗면 실측 단면(시각 메시, y=±0.60): x -0.08→z 0.315 · x 0.02→0.280 · x 0.10→0.231 (앞으로 내려가는 곡면).
        # 평판을 띄우지 않고 두 번 꺾인 판금 브래킷이 곡면에 밀착하고, 받침 기둥이 판에서 솟아 목·T 바를 받친다.
        prof = hcfg.get('surface_profile', [[-0.090, 0.318], [0.020, 0.280], [0.100, 0.232]])
        sheet_t = 0.006
        boxes = {}
        for k in range(len(prof) - 1):
            (xa, za), (xb, zb) = prof[k], prof[k + 1]
            ang = math.atan2(za - zb, xb - xa)                     # 앞쪽(+x)으로 내려가는 각
            ln = math.hypot(xb - xa, zb - za)
            nx, nz = math.sin(ang), math.cos(ang)                   # 판 바깥 법선
            cxm, czm = 0.5 * (xa + xb) + nx * sheet_t / 2, 0.5 * (za + zb) + nz * sheet_t / 2
            boxes[f'bracket_{k}'] = ((cxm - x_c, 0.0, pz(czm)), (ln + 0.004, width + 0.016, sheet_t), 'satin', math.degrees(ang))
        # 받침 기둥: 앞 판에서 목 아래(base_z1)까지, 아래 끝은 범퍼 살 속으로 들어가 이음매가 보이지 않음
        ped_bot = float(hcfg.get('pedestal_bottom_z_m', 0.228))
        # 핀 하나: 브래킷에서 목 위 끝까지 같은 두께로 이어짐 (아래 끝은 범퍼 살 속으로 숨김)
        fin_top = base_z1 + neck_h
        boxes['fin'] = ((0.0, 0.0, pz(0.5 * (ped_bot + fin_top))), (neck_t, width - 0.010, fin_top - ped_bot), 'satin', 0.0)
        # 볼트: 앞쪽 판, 핀 양옆 (뒤쪽 판은 인식 마커 라벨 자리)
        (xa, za), (xb, zb) = prof[1], prof[2]
        ang0 = math.atan2(za - zb, xb - xa)
        tb = min(1.0, max(0.0, (x_c - xa) / max(xb - xa, 1e-6)))
        bx = xa + tb * (xb - xa)
        bz = za + tb * (zb - za) + math.cos(ang0) * (sheet_t + 0.003)
        bxo = bx + math.sin(ang0) * (sheet_t + 0.003)
        cyls = {
            # 둥근 T 바: 긴 축(y) 방향 원기둥, 지름 65mm → 목(35mm)보다 15mm씩 넓어 패드 위에 걸림
            'tbar': ((0.0, 0.0, bar_zc), bar_r, width, 'Y', 'satin', True, 0.0),
            'tbar_cap_n': ((0.0, -0.5 * width - 0.002, bar_zc), bar_r * 0.62, 0.004, 'Y', 'chrome', False, 0.0),
            'tbar_cap_p': ((0.0, 0.5 * width + 0.002, bar_zc), bar_r * 0.62, 0.004, 'Y', 'chrome', False, 0.0),
            'bolt_a': ((bxo - x_c, -0.041, pz(bz)), 0.006, 0.006, 'Z', 'chrome', False, math.degrees(ang0)),
            'bolt_b': ((bxo - x_c, 0.041, pz(bz)), 0.006, 0.006, 'Z', 'chrome', False, math.degrees(ang0)),
        }
        for nm, (c, sz, mk, ry) in boxes.items():
            cube = UsdGeom.Cube.Define(stage, f'{hpath}/{nm}')
            cube.CreateSizeAttr(1.0)
            cx = UsdGeom.Xformable(cube.GetPrim())
            cx.ClearXformOpOrder()
            cx.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
            if abs(ry) > 1e-6:
                cx.AddRotateYOp().Set(float(ry))
            cx.AddScaleOp().Set(Gf.Vec3f(*map(float, sz)))
            _finish(cube.GetPrim(), mk, True)
        for nm, (c, r, h, ax, mk, col, ry) in cyls.items():
            cy = UsdGeom.Cylinder.Define(stage, f'{hpath}/{nm}')
            cy.CreateRadiusAttr(float(r))
            cy.CreateHeightAttr(float(h))
            cy.CreateAxisAttr(ax)
            cx = UsdGeom.Xformable(cy.GetPrim())
            cx.ClearXformOpOrder()
            cx.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
            if abs(ry) > 1e-6:
                cx.AddRotateYOp().Set(float(ry))
            _finish(cy.GetPrim(), mk, col)
        # 인식 마커 라벨 (ArUco): 뒤쪽 판 윗면에 붙인 흰 바탕 라벨 · 손목 카메라가 손잡이 위치·범퍼 자세를 잰다
        mk_cfg = hcfg.get('marker') or {}
        if mk_cfg.get('enabled', True):
            mid = int(mk_cfg.get('ids', {'neg': 10, 'pos': 11})[side])
            info = _add_marker_label(stage, f'{hpath}/marker_label', prof[0], prof[1], x_c, neck_zc, sheet_t,
                                     mid, float(mk_cfg.get('size_m', 0.050)), float(mk_cfg.get('label_m', 0.070)),
                                     float(mk_cfg.get('x_m', -0.045)))
            layout = hcfg.setdefault('marker_layout', {})
            layout[side] = dict(info, id=mid)
            layout['y_abs'] = y_abs
            # 루트→강체 고정 변환 (에셋 CAD 값, USD 행벡터 규약) · 마커로 잰 루트 자세를 강체 자세로 바꿀 때 사용
            layout['root_in_rb'] = [[float(M_root_in_rb[i][j]) for j in range(4)] for i in range(4)]
        out[side] = hpath
    print(f'[unified_env] 범퍼 운반 손잡이 장착: {list(out.values())} (x={x_c} y=±{y_abs} 목 {neck_t*1000:.0f}mm)', flush=True)
    return out


def spawn_dynamic_item(
    stage: Usd.Stage,
    prim_path: str,
    usd_spec: str,
    xy: Tuple[float, float],
    support_top_z: float,
    yaw_deg: float = 0.0,
    target_max_len: Optional[float] = None,
    yup_to_zup: bool = False,
    mass_kg: float = 0.4,
    fallback_size: Tuple[float, float, float] = (0.18, 0.06, 0.04),
    fallback_color: Tuple[float, float, float] = (0.85, 0.52, 0.16),
    custom_data: Optional[dict] = None,
    asset_required: bool = False,
) -> dict:
    """실제 USD 에셋(또는 에셋 미설치 환경용 물리 대역 상자)을 지정 지지면 높이 위에 관통 없이 배치한다."""
    UsdGeom.Xform.Define(stage, str(Path(prim_path).parent))
    resolved = _resolve_asset_path(usd_spec)
    if resolved is None and asset_required:      # 저장소 에셋이 없는데 대역 상자로 조용히 바꾸지 않는다
        raise FileNotFoundError(f'{prim_path}: {usd_spec}')
    bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])

    if resolved is not None:
        root = UsdGeom.Xform.Define(stage, prim_path).GetPrim()
        root.GetReferences().AddReference(str(resolved))
        xf = UsdGeom.Xformable(root)
        xf.ClearXformOpOrder()
        t_op = xf.AddTranslateOp()
        t_op.Set(Gf.Vec3d(float(xy[0]), float(xy[1]), 0.0))
        xf.AddRotateZOp().Set(float(yaw_deg))
        if yup_to_zup:
            xf.AddRotateXOp().Set(90.0)
        scale_factor = 1.0
        if target_max_len is not None and target_max_len > 0:
            bbc.Clear()
            rng0 = bbc.ComputeWorldBound(root).ComputeAlignedRange()
            if not rng0.IsEmpty():
                sz0 = np.array(rng0.GetMax(), dtype=float) - np.array(rng0.GetMin(), dtype=float)
                cur_max = float(np.max(sz0))
                if cur_max > 1e-5:
                    scale_factor = float(target_max_len) / cur_max
                    xf.AddScaleOp().Set(Gf.Vec3f(scale_factor, scale_factor, scale_factor))

        bbc.Clear()
        rng = bbc.ComputeWorldBound(root).ComputeAlignedRange()
        lo = np.array(rng.GetMin(), dtype=float)
        dz = (float(support_top_z) + 0.003) - float(lo[2])
        t_op.Set(Gf.Vec3d(float(xy[0]), float(xy[1]), dz))

        has_rb = False
        rb_prim_path = prim_path
        has_any_collider = any(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(root))
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                has_rb = True
                rb_prim_path = str(p.GetPath())
                rb = UsdPhysics.RigidBodyAPI(p)
                rb.CreateRigidBodyEnabledAttr().Set(True)
                rb.CreateKinematicEnabledAttr().Set(False)
                if mass_kg:
                    UsdPhysics.MassAPI.Apply(p).CreateMassAttr(float(mass_kg))
                if PhysxSchema is not None:
                    prb = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
                    if resolved.name == 'Front_Bumper.usd':
                        prb.CreateEnableCCDAttr().Set(False)
                        prb.CreateEnableSpeculativeCCDAttr().Set(True)
                        prb.CreateLinearDampingAttr().Set(0.25)
                        prb.CreateAngularDampingAttr().Set(0.35)
                    else:
                        prb.CreateEnableCCDAttr().Set(True)
                        prb.CreateLinearDampingAttr().Set(0.15)
                        prb.CreateAngularDampingAttr().Set(0.25)
            # 중요: 이미 전용 충돌체가 작성된 에셋(Front_Bumper.usd CoverCollider* 81개, spanner_Wrench.usda 등)은
            # 시각 메쉬에 추가 충돌체를 덮어쓰면 오목 포켓이 막히므로 건드리지 않고,
            # 충돌체가 없는 공구(drill.usda, socket_wrench.usda 등)에만 convexDecomposition을 적용한다.
            if not has_any_collider and p.IsA(UsdGeom.Mesh) and not p.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI.Apply(p)
                if PhysxSchema is not None:
                    UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr().Set('convexDecomposition')
                    cd_api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(p)
                    cd_api.CreateMaxConvexHullsAttr().Set(32)
                    cd_api.CreateVoxelResolutionAttr().Set(500000)
                else:
                    UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr().Set('convexHull')
        if not has_rb:
            UsdPhysics.RigidBodyAPI.Apply(root).CreateKinematicEnabledAttr().Set(False)
            UsdPhysics.MassAPI.Apply(root).CreateMassAttr(float(mass_kg))
            if PhysxSchema is not None:
                prb_root = PhysxSchema.PhysxRigidBodyAPI.Apply(root)
                prb_root.CreateEnableCCDAttr().Set(True)
                prb_root.CreateLinearDampingAttr().Set(0.15)
                prb_root.CreateAngularDampingAttr().Set(0.25)

        imat_path = '/World/items/item_grip_material'
        if not stage.GetPrimAtPath(imat_path).IsValid():
            imat = UsdShade.Material.Define(stage, imat_path)
            ipm = UsdPhysics.MaterialAPI.Apply(imat.GetPrim())
            ipm.CreateStaticFrictionAttr().Set(1.10)
            ipm.CreateDynamicFrictionAttr().Set(1.05)
        imat_obj = UsdShade.Material(stage.GetPrimAtPath(imat_path))
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(p).Bind(
                    imat_obj, UsdShade.Tokens.strongerThanDescendants, 'physics'
                )

        if resolved.name == 'Front_Bumper.usd':
            _rebind_sonata_materials(stage, root, str(resolved), str(asset_path('car')))
        source_kind = str(resolved)
    else:
        sx, sy, sz = (float(v) for v in fallback_size)
        cube = UsdGeom.Cube.Define(stage, prim_path)
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(*fallback_color)])
        root = cube.GetPrim()
        xf = UsdGeom.Xformable(root)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]), float(xy[1]), float(support_top_z) + sz / 2.0 + 0.003))
        xf.AddRotateZOp().Set(float(yaw_deg))
        xf.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
        UsdPhysics.CollisionAPI.Apply(root)
        UsdPhysics.RigidBodyAPI.Apply(root).CreateKinematicEnabledAttr().Set(False)
        UsdPhysics.MassAPI.Apply(root).CreateMassAttr(float(mass_kg))
        source_kind = f'proxy_box({sx:.3f}x{sy:.3f}x{sz:.3f})'
        rb_prim_path = prim_path

    if custom_data:
        for k, v in custom_data.items():
            root.SetCustomDataByKey(k, v)

    bbc.Clear()
    rng_f = bbc.ComputeWorldBound(root).ComputeAlignedRange()
    lo_f = np.array(rng_f.GetMin(), dtype=float)
    hi_f = np.array(rng_f.GetMax(), dtype=float)
    return {
        'prim': prim_path,
        'rb_prim': rb_prim_path,
        'source': source_kind,
        'bbox_min': np.round(lo_f, 4).tolist(),
        'bbox_max': np.round(hi_f, 4).tolist(),
        'mass_kg': float(mass_kg),
    }


def _selected_tool_table_items(ucfg: dict) -> dict:
    table_set = ucfg.get('tool_table_set', 'toolbox')
    if table_set == 'tools':
        return ucfg.get('tool_table_items') or {}
    if table_set == 'toolbox':
        return toolbox_slots() if ucfg.get('spawn_toolbox_slots') else (ucfg.get('toolbox_table_items') or {})
    raise ValueError(f'unified_env.tool_table_set={table_set!r}: tools 또는 toolbox 필요')


def tool_table_surface_z(stage):
    top = stage.GetPrimAtPath('/World/ToolTable/Top')
    if top and top.IsActive():
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        bounds = cache.ComputeWorldBound(top).ComputeAlignedRange()
        if not bounds.IsEmpty():
            return float(bounds.GetMax()[2])
    return None


def setup_unified_scene(stage: Usd.Stage, cfg: dict) -> dict:
    """통일된 로봇 하드웨어 + 긴 공구 테이블 물체 + 범퍼 픽업/수령 거치대를 한 번에 조립한다."""
    ucfg = cfg.get('unified_env') or {}
    if not ucfg.get('enabled', True):
        return {'enabled': False}

    tool_specs = _selected_tool_table_items(ucfg)
    summary = {'enabled': True, 'robots': {}, 'tool_table_items': {}, 'bumper': {}}

    # 0. PR #35 / PR #36 physics_collision.configure_physics 동일 기준: PhysicsScene CCD 활성화 (얇은 공구/범퍼 날개 터널링 원천 차단)
    if PhysxSchema is not None:
        scene_prim = stage.GetPrimAtPath('/World/PhysicsScene')
        if not (scene_prim and scene_prim.IsValid()):
            for sp in stage.Traverse():
                if sp.IsA(UsdPhysics.Scene):
                    scene_prim = sp
                    break
        if scene_prim and scene_prim.IsValid():
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                PhysxSchema.PhysxSceneAPI.Apply(scene_prim).CreateEnableCCDAttr().Set(True)

    # 1. 모든 활성 로봇(robot1~N) 공용 하드웨어 조립
    hw = ucfg.get('robot_hardware') or {}
    arm_raise = float(hw.get('arm_raise_m', robot_model()['arm_raise_m']))
    mimic_freq = float(hw.get('mimic_freq', 25000.0))
    mimic_damp = float(hw.get('mimic_damping', 0.7))
    pad_cap = str(hw.get('pad_cap', 'taper'))
    cap_layer = float(hw.get('cap_layer_m', 0.002))
    cap_taper = float(hw.get('cap_taper_m', 0.003))
    pad_mu = float(hw.get('pad_mu', 3.00))
    pad_torsion = float(hw.get('pad_torsion_m', 0.14))
    # 2F-140 손가락 force drive 상한 (실험 시 COOP_FINGER_MAX_F 로 덮어씀)
    finger_max_f = float(os.environ.get('COOP_FINGER_MAX_F', hw.get('finger_max_force', 55.0)))

    for rcfg in cfg.get('robots', []):
        rname = rcfg['name']
        rprim = rcfg['prim']
        if not stage.GetPrimAtPath(rprim).IsValid():
            continue
        deinst = robot_hardware.deinstance_link_visuals(stage, rprim)
        kind = str(rcfg.get('hardware', 'gripper'))      # gripper = 2F-140 투핑거 · suction = 4컵 흡착
        pedestal = str(hw.get('pedestal', 'column'))      # column = 기존 기둥 라이저 · tray = 일체형 블록 + 홈
        ped = robot_hardware.raise_arm_mount(stage, rprim, arm_raise, pedestal=kind if pedestal == 'tray' else 'column',
                                             require_baked=cfg.get('tray_profile') == 'pocket')
        print(f'[unified_env] {rname}: hardware={kind} pedestal={((ped or {}).get("pedestal") or {}).get("kind")}', flush=True)
        mimic_n, caps, suction = 0, None, None
        if kind == 'suction':
            suction = robot_hardware.install_suction_tool(stage, rprim)
            rcfg['tcp_prim'] = suction['tcp']
        else:
            mimic_n = robot_hardware.configure_mimic_joints(stage, rprim, freq=mimic_freq, damping=mimic_damp)
            robot_hardware.apply_rubber_pads(
                stage, rprim, mu=pad_mu, torsion=pad_torsion, compliant_k=0.0, compliant_d=0.0,
            )
            caps = robot_hardware.attach_rubber_caps(
                stage, rprim, lambda p: stage_world_pose(stage, p),
                pad_cap=pad_cap, cap_layer=cap_layer, cap_taper=cap_taper, torsion=pad_torsion,
            )
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            src_ad = stage.GetPrimAtPath(f'{rprim}/gripper_ur_to_robotiq_link')
            tgt_br1 = stage.GetPrimAtPath(f'{rprim}/d455_bracket_link/GraspBracketCollision_1')
            if src_ad and tgt_br1:
                UsdPhysics.FilteredPairsAPI.Apply(src_ad).CreateFilteredPairsRel().AddTarget(tgt_br1.GetPath())
            if PhysxSchema is not None:
                for body in Usd.PrimRange(stage.GetPrimAtPath(rprim)):
                    if body.HasAPI(UsdPhysics.RigidBodyAPI) and body.GetName().startswith(('ur_', 'gripper_', 'd455_')):
                        PhysxSchema.PhysxRigidBodyAPI.Apply(body).CreateEnableSpeculativeCCDAttr().Set(True)
        condition_mecanum_base_60hz(stage, rprim, physics_hz=float(cfg.get('physics_hz', 60.0)))
        configure_robot_drives(stage, rprim, finger_max_f=finger_max_f, physics_hz=float(cfg.get('physics_hz', 60.0)))
        if ped and (ped.get('pedestal') or {}).get('slots'):                   # 일체형 트레이: 첫 홈을 기본 놓는 곳으로
            slots = ped['pedestal']['slots']
            default_slot = robot_hardware.POCKET['default_slots'][kind]
            tray_info = {'tray_prim': slots[default_slot]['prim'], 'slots': slots}
            rcfg['base_tray_slot_size'] = slots[default_slot]['size_m']
            rcfg['base_tray_slots'] = {k: v['prim'] for k, v in slots.items()}
            rcfg['base_tray_slot_sizes'] = {k: v['size_m'] for k, v in slots.items()}
        else:
            tray_info = build_robot_base_tray(stage, rprim, rname)
        rcfg['base_tray_prim'] = tray_info['tray_prim']
        summary['robots'][rname] = {
            'deinstanced_visuals': deinst,
            'pedestal': ped,
            'mimic_joints': mimic_n,
            'rubber_caps': caps,
            'base_tray': tray_info,
            'hardware': kind,
            'suction_tool': suction,
        }

    # 2. 긴 공구함 테이블(/World/ToolTable, 상판 z=0.45m) 더미 비활성화 + 3종 물체 배치
    table_prim = stage.GetPrimAtPath('/World/ToolTable')
    disabled_placeholders = []
    if table_prim and table_prim.IsValid():
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for dummy in ('Tool0', 'Tool1', 'Tool2'):
                dp = stage.GetPrimAtPath(f'/World/ToolTable/{dummy}')
                if dp and dp.IsValid() and dp.IsActive():
                    dp.SetActive(False)
                    disabled_placeholders.append(f'/World/ToolTable/{dummy}')

    # 원본 팀 USD 는 수정하지 않고 세션 레이어에서만 비활성화한다 (범퍼 협동 운반 회전 경로를 막는 정적 장애물 제거).
    removed_prims = []
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in (ucfg.get('remove_prims') or []):
            rp_ = stage.GetPrimAtPath(str(path))
            if rp_ and rp_.IsValid() and rp_.IsActive():
                rp_.SetActive(False)
                removed_prims.append(str(path))
    if removed_prims:
        print(f'[unified_env] 장애물 prim 비활성화: {removed_prims}', flush=True)

    # Keep authored collision geometry in the map and PhysX while excluding display props from RGB-D.
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in ucfg.get('hide_prims', ()):
            prop = UsdGeom.Imageable(stage.GetPrimAtPath(path))
            if not prop:
                print(f'[unified_env] 렌더링에서 숨길 수 없는 prim: {path}', flush=True)
                continue
            prop.MakeInvisible()
            print(f'[unified_env] RGB-D 렌더링에서 장식용 prim 숨김: {path}', flush=True)

    table_top_z = tool_table_surface_z(stage)

    if tool_specs and table_top_z is None:
        raise ValueError("Missing tool table surface: /World/ToolTable/Top")

    for item_id, spec in tool_specs.items():
        spec = with_asset(spec)
        info = spawn_dynamic_item(
            stage=stage,
            prim_path=spec['prim'],
            usd_spec=spec.get('usd', ''),
            xy=tuple(spec['xy']),
            support_top_z=table_top_z,
            yaw_deg=float(spec.get('yaw_deg', 0.0)),
            target_max_len=spec.get('target_max_len'),
            yup_to_zup=bool(spec.get('yup_to_zup', False)),
            mass_kg=float(spec.get('mass_kg', 0.4)),
            fallback_size=tuple(spec.get('fallback_size', [0.20, 0.06, 0.04])),
            asset_required=bool(spec.get('asset_required', False)),
        )
        summary['tool_table_items'][item_id] = info
    summary['disabled_tool_placeholders'] = disabled_placeholders

    # 3. 범퍼 픽업 거치대(빨간 동그라미) + 범퍼 1개 + 차량 리프트 개수만큼 작업자 트레이 옆 범퍼 수령 거치대 배치
    bcfg = ucfg.get('bumper_transport') or {}
    if bcfg.get('enabled', True):
        p_stand = bcfg['pickup_stand']
        p_yaw = float(p_stand.get('station_yaw_deg', 90.0))
        v_p = np.array([math.cos(math.radians(p_yaw)), math.sin(math.radians(p_yaw))], float)
        p_center = np.asarray(p_stand['xy'], float)[:2] - 0.075 * v_p
        p_info = build_pickup_bumper_stand(
            stage,
            prim_root=p_stand.get('prim', '/World/items/fixture_bumper_stand'),
            stand_xy=(float(p_center[0]), float(p_center[1])),
            stand_z=float(p_stand.get('top_z', 0.25)),
            station_yaw_deg=p_yaw,
        )
        p_info['bumper_target_xy'] = [float(p_stand['xy'][0]), float(p_stand['xy'][1])]
        bumper_yaw = p_yaw - 180.0
        bumper = with_asset({'asset': bcfg['bumper_asset']})
        bumper_info = spawn_dynamic_item(
            stage=stage,
            prim_path=bcfg.get('bumper_prim', '/World/coop_bumper'),
            usd_spec=bumper['usd'],
            xy=tuple(p_stand['xy']),
            support_top_z=float(p_stand.get('top_z', 0.25)) + 0.005,
            yaw_deg=bumper_yaw,
            mass_kg=float(bumper['mass_kg']),
            fallback_size=tuple(bumper['fallback_size']),
            asset_required=True,
            fallback_color=(0.22, 0.26, 0.34),
            custom_data={'coop:required_robots': 2, 'coop:item_class': 'front_bumper'},
        )
        bcfg['bumper_rb_prim'] = bumper_info['rb_prim']
        hcfg = bcfg.get('handles') or {}
        if hcfg.get('enabled', False):
            bumper_info['handles'] = attach_bumper_transport_handles(
                stage, bcfg.get('bumper_prim', '/World/coop_bumper'), bumper_info['rb_prim'], hcfg)
        reserve_infos = {}
        for rkey, rstand in (bcfg.get('reserve_stands') or {}).items():
            rs_yaw = float(rstand.get('station_yaw_deg', p_yaw))
            v_rs = np.array([math.cos(math.radians(rs_yaw)), math.sin(math.radians(rs_yaw))], float)
            rs_center = np.asarray(rstand['xy'], float)[:2] - 0.075 * v_rs
            rs_stand_info = build_pickup_bumper_stand(
                stage,
                prim_root=rstand['stand_prim'],
                stand_xy=(float(rs_center[0]), float(rs_center[1])),
                stand_z=float(rstand.get('top_z', 0.25)),
                station_yaw_deg=rs_yaw,
            )
            rs_stand_info['bumper_target_xy'] = [float(rstand['xy'][0]), float(rstand['xy'][1])]
            rs_bumper_prim = rstand['bumper_prim']
            rs_bumper_info = spawn_dynamic_item(
                stage=stage,
                prim_path=rs_bumper_prim,
                usd_spec=bumper['usd'],
                xy=tuple(rstand['xy']),
                support_top_z=float(rstand.get('top_z', 0.25)) + 0.005,
                yaw_deg=rs_yaw - 180.0,
                mass_kg=float(bumper['mass_kg']),
                fallback_size=tuple(bumper['fallback_size']),
                asset_required=True,
                fallback_color=(0.22, 0.26, 0.34),
                custom_data={'coop:required_robots': 2, 'coop:item_class': 'front_bumper', 'coop:reserve_row': str(rkey)},
            )
            if hcfg.get('enabled', False):
                rs_bumper_info['handles'] = attach_bumper_transport_handles(
                    stage, rs_bumper_prim, rs_bumper_info['rb_prim'], hcfg)
            reserve_infos[rkey] = {'stand': rs_stand_info, 'bumper': rs_bumper_info}
        recv_infos = {}
        for key, rspec in (bcfg.get('receiving_stands') or {}).items():
            r_yaw = float(rspec.get('station_yaw_deg', 90.0))
            v_r = np.array([math.cos(math.radians(r_yaw)), math.sin(math.radians(r_yaw))], float)
            r_center = np.asarray(rspec['xy'], float)[:2] - 0.075 * v_r
            recv_infos[key] = build_receiving_bumper_stand(
                stage,
                prim_root=rspec['prim'],
                stand_xy=(float(r_center[0]), float(r_center[1])),
                stand_z=float(rspec.get('top_z', 0.25)),
                station_yaw_deg=r_yaw,
            )
            recv_infos[key]['bumper_target_xy'] = [float(rspec['xy'][0]), float(rspec['xy'][1])]
        summary['bumper'] = {
            'pickup_stand': p_info,
            'bumper': bumper_info,
            'reserve_rows': reserve_infos,
            'receiving_stands': recv_infos,
        }

    print(
        f'[unified_env] 통일 환경 구성 완료: 로봇={list(summary["robots"])}, '
        f'공구함물체={list(summary["tool_table_items"])}, '
        f'수령거치대={list((summary.get("bumper") or {}).get("receiving_stands", {}))}',
        flush=True,
    )
    return summary


def verify_unified_stage(stage: Usd.Stage, cfg: dict) -> dict:
    """GPU 없이 CPU(OpenUSD)만으로 하드웨어 조립, 테이블 지지, 거치대 및 이동 통로 무충돌 여유를 검증한다."""
    ucfg = cfg.get('unified_env') or {}
    tool_specs = _selected_tool_table_items(ucfg)
    tray_ped = (ucfg.get('robot_hardware') or {}).get('pedestal', 'column') == 'tray'
    bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    errors = []
    checks = {}

    # 정적 환경 장애물 수집 (바닥 표시선 z<=0.02 제외)
    static_obstacles = {}
    ignore = {
        'PhysicsScene', 'DomeLight', 'Floor', 'ExteriorApron', 'ChargingArea',
        'VehicleRoutes', 'items', 'SonataLooks', 'coop_bumper',
    }
    for p in stage.GetPrimAtPath('/World').GetChildren():
        nm = p.GetName()
        if nm in ignore or nm.startswith('robot') or nm.endswith('ROS2'):
            continue
        r = bbc.ComputeWorldBound(p).ComputeAlignedRange()
        if not r.IsEmpty() and r.GetMax()[2] > 0.02:
            static_obstacles[nm] = (np.array(r.GetMin(), float), np.array(r.GetMax(), float))

    # 1) 로봇 하드웨어 검증
    for rcfg in cfg.get('robots', []):
        rn, rp = rcfg['name'], rcfg['prim']
        wrist = load_common('manipulation/observation_profiles.yaml')['wrist']
        reqs = [f'{rp}/{wrist["prim_suffix"]}']
        if tray_ped:
            reqs.append(f'{rp}/mid_mount/arm_pedestal/block')
        else:
            base = f'{rp}/chassis_link'
            if not stage.GetPrimAtPath(base).IsValid():
                base = f'{rp}/base_link'
            reqs += [f'{rp}/mid_mount/arm_pedestal/column', f'{base}/place_tray/plate']
        if rcfg.get('hardware', 'gripper') == 'suction':
            reqs += [f'{rp}/ur_tool0/SuctionTool', f'{rp}/ur_tool0/suction_center']
        else:
            pad_cap_kind = (ucfg.get('robot_hardware') or {}).get('pad_cap', 'flat')
            if pad_cap_kind == 'taper':
                reqs += [f'{rp}/gripper_left_inner_finger_pad/collisions/rubber_cap_taper',
                         f'{rp}/gripper_right_inner_finger_pad/collisions/rubber_cap_taper']
            elif pad_cap_kind == 'flat':
                reqs += [f'{rp}/gripper_left_inner_finger_pad/collisions/rubber_cap_layer',
                         f'{rp}/gripper_right_inner_finger_pad/collisions/rubber_cap_layer']
        for req_sub in reqs:
            if not stage.GetPrimAtPath(req_sub).IsValid():
                errors.append(f'[{rn}] 필수 하드웨어 prim 누락: {req_sub}')
        ub_pose = stage_world_pose(stage, f'{rp}/ur_base_link')
        if ub_pose is None or ub_pose[0][2] < 0.50:
            errors.append(f'[{rn}] UR10e 받침대 상향(+0.25m) 미적용: {ub_pose}')
    checks['robots_verified'] = [r['name'] for r in cfg.get('robots', [])]

    # 2) 긴 공구함 테이블(/World/ToolTable) 선택 세트 지지 검사
    tt_lo, tt_hi = static_obstacles['ToolTable']
    table_top_z = tool_table_surface_z(stage)
    if tool_specs and table_top_z is None:
        errors.append('공구 정리대 상판 누락: /World/ToolTable/Top')
    for dummy in ('Tool0', 'Tool1', 'Tool2'):
        dp = stage.GetPrimAtPath(f'/World/ToolTable/{dummy}')
        if dp and dp.IsValid() and dp.IsActive():
            errors.append(f'더미 블록 활성 상태 잔존: /World/ToolTable/{dummy}')
    for item_id, spec in tool_specs.items():
        ip = stage.GetPrimAtPath(spec['prim'])
        if not ip or not ip.IsValid():
            errors.append(f'공구함 물체 누락: {item_id} ({spec["prim"]})')
            continue
        rng = bbc.ComputeWorldBound(ip).ComputeAlignedRange()
        lo, hi = np.array(rng.GetMin(), float), np.array(rng.GetMax(), float)
        if not (lo[0] >= tt_lo[0] + 0.05 and hi[0] <= tt_hi[0] - 0.05 and lo[1] >= tt_lo[1] + 0.03 and hi[1] <= tt_hi[1] - 0.03):
            errors.append(f'공구함 물체 {item_id} 상판 이탈 위험: item={lo[:2]}..{hi[:2]}, table={tt_lo[:2]}..{tt_hi[:2]}')
        if table_top_z is not None and not (-0.01 <= lo[2] - table_top_z <= 0.05):
            errors.append(f'공구함 물체 {item_id} 바닥 높이 비정상: z_min={lo[2]:.3f}, 상판={table_top_z:.3f}')
    checks['tool_table_items_verified'] = list(tool_specs)

    # 3) 범퍼 픽업/수령 거치대(리프트 개수=2개 일치) 및 2대 협동 대형 정차·통로 여유 검사
    bcfg = (ucfg.get('bumper_transport') or {})
    recv_stands = bcfg.get('receiving_stands') or {}
    equip_lifts = [k for k, v in (cfg.get('equipment') or {}).items() if v.get('kind') == 'lift']
    if len(recv_stands) != len(equip_lifts):
        errors.append(f'수령 거치대 개수({len(recv_stands)}) != 차량 리프트 개수({len(equip_lifts)})')
    for rm_path in (ucfg.get('remove_prims') or []):
        rm_prim = stage.GetPrimAtPath(str(rm_path))
        if rm_prim and rm_prim.IsValid() and rm_prim.IsActive():
            errors.append(f'비활성화 대상 prim 활성 상태 잔존: {rm_path}')
    for rkey, rstand in (bcfg.get('reserve_stands') or {}).items():
        for req_p in (rstand['stand_prim'], rstand['bumper_prim']):
            rp_ = stage.GetPrimAtPath(req_p)
            if not rp_ or not rp_.IsValid():
                errors.append(f'예비 범퍼 행 [{rkey}] prim 누락: {req_p}')

    def min_clearance_2d(xy_min, xy_max, skip_names=()):
        best = (float('inf'), '')
        for nm, (olo, ohi) in static_obstacles.items():
            if nm in skip_names:
                continue
            # StationN 의 바닥 페인트 Zone(z=0.006)을 제외한 실제 기둥/차량과 비교
            if nm in ('Station1', 'Station2'):
                # 실제 기둥 범위 = Station 중심 x ±2.0m · y ±2.8m
                mx, my = 0.5 * (olo[0] + ohi[0]), 0.5 * (olo[1] + ohi[1])
                olo = np.array([mx - 2.0, my - 2.8, 0.0])
                ohi = np.array([mx + 2.0, my + 2.8, 3.0])
            dx = max(0.0, float(olo[0] - xy_max[0]), float(xy_min[0] - ohi[0]))
            dy = max(0.0, float(olo[1] - xy_max[1]), float(xy_min[1] - ohi[1]))
            d = math.hypot(dx, dy)
            if dx == 0.0 and dy == 0.0:
                overlap = min(xy_max[0] - olo[0], ohi[0] - xy_min[0], xy_max[1] - olo[1], ohi[1] - xy_min[1])
                d = -float(overlap)
            if d < best[0]:
                best = (d, nm)
        return best

    # 양옆 파지 대형 외곽 폭: 중심 기준 좌우 ±1.69m, 전후 [-1.10, +0.35]m (yaw=+90° 기준)
    stand_clearances = {}
    all_stands = {'pickup': bcfg['pickup_stand'], **recv_stands}
    for tag, st in all_stands.items():
        sx, sy = float(st['xy'][0]), float(st['xy'][1])
        box_min = np.array([sx - 1.69, sy - 1.60])
        box_max = np.array([sx + 1.69, sy + 0.35])
        clr, nearest = min_clearance_2d(box_min, box_max)
        stand_clearances[tag] = {'min_clearance_m': round(clr, 3), 'nearest_obstacle': nearest}
        if clr < 0.35:
            errors.append(f'거치대 [{tag}] 2대 협동 파지 구역 장애물 간섭 위험: 여유 {clr:.3f}m ({nearest})')

    # 큰 길 운반 통로 (corridor_xy 모서리 → 마지막 수령 거치대 · 앞으로 갈 때 대형 반폭 1.69m) 여유 검사
    cx, cy = (float(v) for v in bcfg['corridor_xy'])
    far_x = max(float(s['xy'][0]) for s in recv_stands.values())
    corr_clr, corr_obs = min_clearance_2d(np.array([cx - 1.69, cy - 1.69]), np.array([far_x + 1.69, cy + 1.69]))
    checks['stand_clearances'] = stand_clearances
    checks['corridor_clearance'] = {'min_clearance_m': round(corr_clr, 3), 'nearest_obstacle': corr_obs}
    if corr_clr < 0.50:
        errors.append(f'협동 운반 통로(y={cy}m) 여유 부족: {corr_clr:.3f}m ({corr_obs})')

    return {'ok': len(errors) == 0, 'errors': errors, 'checks': checks}


# ── main #45 시험 품목 (opt-in) ─────────────────────────────────────────
def _trial_cube(stage, path, center, size):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def _trial_spawn_item(stage, bounds, root, item_id, spec):
    support = stage.GetPrimAtPath(spec['support_prim'])
    if not support or not support.IsActive():
        raise ValueError(f'{item_id}: missing support {spec["support_prim"]}')
    box = bounds.ComputeWorldBound(support).ComputeAlignedRange()
    low, high = box.GetMin(), box.GetMax()
    x, y = spec['xy_m']
    width, length, height = spec['placeholder_size_m']
    if not (low[0] <= x - width / 2 < x + width / 2 <= high[0]
            and low[1] <= y - length / 2 < y + length / 2 <= high[1]):
        raise ValueError(f'{item_id}: placeholder exceeds support bounds')
    path = f'{root}/{item_id}'
    body = UsdGeom.Xform.Define(stage, path)
    body.AddTranslateOp().Set(Gf.Vec3d(x, y, high[2] + height / 2))
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(spec['placeholder_mass_kg'])
    _trial_cube(stage, f'{path}/collision', (0, 0, 0), (width, length, height))


def _trial_mount_tray(stage, bounds, robot, spec):
    root = robot['prim']
    chassis = stage.GetPrimAtPath(f'{root}/chassis_link')
    top = stage.GetPrimAtPath(f'{root}/top_link')
    if not chassis or not top or not chassis.HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError(f'{root}: trial tray requires chassis rigid body and top_link')
    chassis_inverse = UsdGeom.Xformable(chassis).ComputeLocalToWorldTransform(0).GetInverse()
    # Project the top-link bound corners onto the chassis vertical axis.
    top_bound = bounds.ComputeWorldBound(top)
    low, high = top_bound.GetRange().GetMin(), top_bound.GetRange().GetMax()
    to_chassis = top_bound.GetMatrix() * chassis_inverse
    z = max(to_chassis.Transform(Gf.Vec3d(x, y, z))[2]
            for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2]))
    path = f'{chassis.GetPath()}/integration_tray'
    tray = UsdGeom.Xform.Define(stage, path)
    tray.AddTranslateOp().Set(Gf.Vec3d(*spec['xy_m'], z + spec['gap_m']))
    width, length = spec['size_m']
    plate, wall, rim = (spec[key] for key in ('plate_m', 'wall_m', 'rim_m'))
    _trial_cube(stage, f'{path}/floor', (0, 0, plate / 2), (width, length, plate))
    lip_z = plate + rim / 2
    for label, side in (('low', -1), ('high', 1)):
        _trial_cube(stage, f'{path}/rim_x_{label}', (side * (width - wall) / 2, 0, lip_z),
              (wall, length, rim))
        _trial_cube(stage, f'{path}/rim_y_{label}', (0, side * (length - wall) / 2, lip_z),
              (width - 2 * wall, wall, rim))
    # The divider and outer rims retain the tool box in one compartment.
    divider_y = spec['divider_y_m']
    _trial_cube(stage, f'{path}/tool_divider', (0, divider_y, lip_z),
          (width - 2 * wall, wall, rim))
    for label, y in spec['target_y_m'].items():
        target = UsdGeom.Xform.Define(stage, f'{path}/{label}')
        target.AddTranslateOp().Set(Gf.Vec3d(0, y, plate))


def setup_trial_payloads(stage, cfg):
    """main #45: --environment unified 일 때만 시험 품목(재고 0)과 (선택) 시험 트레이를 세션 레이어에 추가."""
    spec = cfg['unified_env']
    root = '/World/IntegrationPayloads'
    if stage.GetPrimAtPath(root):
        raise ValueError(f'duplicate trial payload root {root}')
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdGeom.Xform.Define(stage, root)
        for item_id, item in spec['trial_items'].items():
            _trial_spawn_item(stage, bounds, root, item_id, item)
        if spec.get('trial_tray', {}).get('enabled', False):   # #43 베이스 트레이와 중복 방지
            for robot in cfg['robots']:
                _trial_mount_tray(stage, bounds, robot, spec['trial_tray'])
