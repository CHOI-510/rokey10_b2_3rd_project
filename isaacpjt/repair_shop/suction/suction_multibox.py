"""Dynamic multi-box suction transport runner for Isaac Sim 5.1.

Implements ``multibox_workflow.Backend`` against the Isaac Sim repair-shop
environment:
1. Plans minimum round-trips via ``multi_box_plan.plan_batches`` (L*2, L*1+S*2, S*3).
2. Before placing each box into the robot pedestal tray, scans the tray with
   the wrist RGB-D camera (``tray_scan.scan_tray``) and compacts existing boxes
   toward -Y via ``multi_box_plan.plan_compaction``, rescanning after each move.
3. Picks each requested L/S box from the shelf via front + top RGB-D CV
   (``cv_box_geometry.detect_horizontal_box``) and places it into the empty
   planned slot.
4. Drives to worker tray ``Tray1``, unloads every box into non-overlapping slots
   (``plan_worker_tray_slots``), verifies the pedestal tray is empty, and
   returns to the shelf for any remaining trips.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--large', type=int, default=1, help='number of L boxes to deliver')
ap.add_argument('--small', type=int, default=2, help='number of S boxes to deliver')
ap.add_argument('--headless', action='store_true')
ap.add_argument('--table-z', type=float, default=0.45, help='worker tray (Tray1) top height in m (scene Tray1/2 top = 0.45 m since #76)')
ap.add_argument('--lower-tray1', action='store_true', help='test only: move the Tray1 prim down so its top is at --table-z')
ap.add_argument('--no-render', action='store_true')
ap.add_argument('--out', default='/tmp/suction_multibox_run')
from shop_config import load_motion as _load_motion
_suc_m = (_load_motion().get('suction') or {})
ap.add_argument('--coaxial-limit', type=float, default=900.0)
ap.add_argument('--shear-limit', type=float, default=450.0)
ap.add_argument('--speed', type=float, default=float(_suc_m.get('speed_scale', 1.8)))
ap.add_argument('--contact-speed', type=float, default=float(_suc_m.get('contact_speed_scale', 1.2)))
ap.add_argument('--base-v', type=float, default=float(_suc_m.get('base_v_mps', 0.30)))
ap.add_argument('--base-w', type=float, default=float(_suc_m.get('base_w_rad_s', 0.40)))
ap.add_argument('--physics-hz', type=float, default=None, help='선택: 물리 주파수 수동 덮어쓰기 (기본=공용 sim_config 60Hz)')
ap.add_argument('--reach', type=float, default=0.72)
ap.add_argument('--max-sim', type=float, default=600.0)
ap.add_argument('--gif-dir', default='')
ap.add_argument('--gif-dt', type=float, default=0.25)
args, kit_args = ap.parse_known_args()
if args.speed <= 0 or args.contact_speed <= 0:
    ap.error('speed multipliers must be positive')
if args.large < 0 or args.small < 0 or (args.large + args.small) == 0:
    ap.error('at least one box must be requested')
kit_args.append('--/app/useFabricSceneDelegate=false')

from multi_box_plan import BOX, TRAY_X, TRAY_Y, WORKER_TRAY_BOUNDS, plan_batches, plan_compaction, plan_worker_tray_slots  # noqa: E402
from multibox_workflow import WorkflowError, compact_for_incoming, run_order  # noqa: E402

planned_batches = plan_batches(args.large, args.small)
worker_slots_by_trip = plan_worker_tray_slots(planned_batches)

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': args.headless, 'extra_args': kit_args})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension('isaacsim.robot.surface_gripper')
app.update()

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from cv_box_geometry import detect_horizontal_box  # noqa: E402
from leader_follower_ctrl import RIDGEBACK_WHEEL_NAMES, MecanumFormationDriver  # noqa: E402
from spawn import load_config, select_robots, spawn_world  # noqa: E402
from tray_scan import scan_tray  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
ROBOT = '/World/robot3'
SHELF = '/World/LargeWarehouse'
SG = f'{ROBOT}/ur_tool0/SurfaceGripper'
CUP_XY = 0.045
TOOL_LEN = 0.137
TABLE_Z = args.table_z
TRAY1 = WORKER_TRAY_BOUNDS
CORRIDOR_Y = -2.80
DROP_X, DROP_Y = 2.90, 2.60
CLOSE_X = 2.64
DELIVER_X = CLOSE_X
ATTACH = [(sx * CUP_XY, sy * CUP_XY) for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1))]


def log(msg):
    print(f'[carry] {msg}', flush=True)


def qmat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_q(m):
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q, float)
    return q / np.linalg.norm(q)


def world_pose(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid():
        return None
    m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    t = m.ExtractTranslation()
    r = m.ExtractRotationQuat()
    return np.array(t, float), np.array([r.GetReal(), *r.GetImaginary()], float)


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def ROT(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])


# ───────────────────────── 장면 준비 ─────────────────────────
cfg = load_config()
cfg.setdefault('unified_env', {}).setdefault('robot_hardware', {})['pedestal'] = 'tray'
select_robots(cfg, 'robot1,robot3')
world = spawn_world(cfg)
if args.physics_hz:
    _dt_ov = 1.0 / float(args.physics_hz)
    world.set_simulation_dt(physics_dt=_dt_ov, rendering_dt=_dt_ov)
stage = omni.usd.get_context().get_stage()
bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
_t1_prim = stage.GetPrimAtPath('/World/Tray1/Top')
if _t1_prim and _t1_prim.IsValid():
    _t1_rng = bbc.ComputeWorldBound(_t1_prim).ComputeAlignedRange()
    _t1_lo, _t1_hi = _t1_rng.GetMin(), _t1_rng.GetMax()
    TRAY1 = (float(_t1_lo[0]), float(_t1_hi[0]), float(_t1_lo[1]), float(_t1_hi[1]))
    DROP_Y = 0.5 * (TRAY1[2] + TRAY1[3])
    if not args.lower_tray1:
        TABLE_Z = float(_t1_hi[2])
    worker_slots_by_trip = plan_worker_tray_slots(planned_batches, bounds=TRAY1)

if args.lower_tray1:
    _t1 = next((p for p in stage.Traverse() if p.GetName() == 'Tray1'), None)
    if _t1 is None:
        raise RuntimeError('--lower-tray1: Tray1 prim not found')
    _top = float(bbc.ComputeWorldBound(_t1).ComputeAlignedRange().GetMax()[2])
    _xf = UsdGeom.Xformable(_t1)
    _old = list(_xf.GetOrderedXformOps())
    _op = _xf.AddTranslateOp(opSuffix='lowerTray1')
    _op.Set(Gf.Vec3d(0, 0, args.table_z - _top))
    _xf.SetXformOpOrder([_op] + _old)
    bbc.Clear()
    print(f'[carry] Tray1 prim={_t1.GetPath()} top {_top:.3f} -> '
          f'{float(bbc.ComputeWorldBound(_t1).ComputeAlignedRange().GetMax()[2]):.3f}', flush=True)


def bbox(path):
    b = bbc.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array(b.GetMin(), float), np.array(b.GetMax(), float)


# Discover upper-shelf stock boxes and sort preferred pick order (center first).
PREFERRED_ORDER = {
    'StockBox_1_1_1_L': 0,
    'StockBox_1_1_0_L': 1,
    'StockBox_1_1_2_L': 2,
    'StockBox_1_1_4_S': 0,
    'StockBox_1_1_3_S': 1,
    'StockBox_1_1_5_S': 2,
}
stock0 = {}
shelf_catalog = {'L': [], 'S': []}
for p in stage.GetPrimAtPath(SHELF).GetChildren():
    name = p.GetName()
    if not name.startswith('StockBox_'):
        continue
    path = p.GetPath().pathString
    b_min, b_max = bbox(path)
    center = (b_min + b_max) / 2
    size = b_max - b_min
    stock0[path] = center.copy()
    if name.startswith('StockBox_1_1_'):
        kind = 'L' if name.endswith('_L') or size[0] > 0.30 else 'S'
        shelf_catalog[kind].append({
            'name': name,
            'path': path,
            'kind': kind,
            'center': center.copy(),
            'size': size.copy(),
            'top_z': float(b_max[2]),
            'used': False,
        })

for kind in ('L', 'S'):
    shelf_catalog[kind].sort(key=lambda item: (PREFERRED_ORDER.get(item['name'], 99), item['name']))

if len(shelf_catalog['L']) < args.large or len(shelf_catalog['S']) < args.small:
    raise RuntimeError(
        f"Requested L={args.large}, S={args.small} exceeds upper shelf stock "
        f"(L={len(shelf_catalog['L'])}, S={len(shelf_catalog['S'])})"
    )

log(f"Planned batches: {planned_batches}")
log(f"Shelf catalog L={[b['name'] for b in shelf_catalog['L']]} S={[b['name'] for b in shelf_catalog['S']]}")

_cp, _cq = world_pose(stage, f'{ROBOT}/chassis_link')
_ap, _ = world_pose(stage, f'{ROBOT}/ur_base_link')
ARM_OFF = float((qmat(_cq).T @ (_ap - _cp))[0])
YAW_W = math.pi
FIRST_KIND = planned_batches[0][0]
FIRST_CENTER = shelf_catalog[FIRST_KIND][0]['center']
DOCK = np.array([FIRST_CENTER[0] + ARM_OFF + args.reach, FIRST_CENTER[1]])
START = DOCK + np.array([0.7, 0.0])
log(f'팔 오프셋 {ARM_OFF:.3f} m · 초기 시작 {START.round(3).tolist()} (서쪽을 봄)')

_rcfg = next(r for r in cfg['robots'] if r['name'] == 'robot3')
_tray_prim = f'{ROBOT}/mid_mount/arm_pedestal/floor_boxes'
if not stage.GetPrimAtPath(_tray_prim).IsValid():
    _tray_prim = _rcfg.get('base_tray_prim') or f'{ROBOT}/chassis_link/place_tray/plate'
assert stage.GetPrimAtPath(_tray_prim).IsValid(), f'베이스 트레이 prim 을 찾지 못함: {_tray_prim}'
_tmn, _tmx = bbox(_tray_prim)
TRAY_REL = qmat(_cq).T @ (np.array([(_tmn[0] + _tmx[0]) / 2, (_tmn[1] + _tmx[1]) / 2, _tmx[2]]) - _cp)
log(f'베이스 트레이({_tray_prim.split("/World/robot3/")[-1]}) 윗면 중심(차체 좌표) {TRAY_REL.round(3).tolist()}')

with Usd.EditContext(stage, stage.GetSessionLayer()):
    root = UsdGeom.Xformable(stage.GetPrimAtPath(ROBOT))
    local = root.GetLocalTransformation()

    def sm(x, y, yaw):
        return Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw))) * \
            Gf.Matrix4d().SetTranslate(Gf.Vec3d(x, y, 0))

    cur = (float(_cp[0]), float(_cp[1]), yaw_of(_cq))
    delta = sm(*cur).GetInverse() * sm(START[0], START[1], YAW_W)
    root.ClearXformOpOrder()
    root.AddTransformOp().Set(local * delta)
    for g in ('/World/Robot1ROS2', '/World/Robot3ROS2'):
        if stage.GetPrimAtPath(g).IsValid():
            stage.GetPrimAtPath(g).SetActive(False)

    assert stage.GetPrimAtPath(f'{ROBOT}/ur_tool0/SuctionTool').IsValid()
    from usd.schema.isaac import robot_schema
    robot_schema.CreateSurfaceGripper(stage, SG)
    jroot = f'{ROBOT}/SuctionJoints'
    UsdGeom.Scope.Define(stage, jroot)
    jpaths = []
    t0p, t0q = world_pose(stage, f'{ROBOT}/ur_tool0')
    w3p, w3q = world_pose(stage, f'{ROBOT}/ur_wrist_3_link')
    t0R, w3R = qmat(t0q), qmat(w3q)
    for i, (sx, sy) in enumerate(ATTACH):
        jp = stage.DefinePrim(f'{jroot}/cup{i}', 'PhysicsJoint')
        robot_schema.ApplyAttachmentPointAPI(jp)
        jp.GetAttribute('isaac:forwardAxis').Set('Z')
        jp.GetAttribute('isaac:clearanceOffset').Set(0.004)
        for ax in ('transX', 'transY', 'transZ', 'rotX', 'rotY', 'rotZ'):
            UsdPhysics.LimitAPI.Apply(jp, ax)
        for ax in ('transX', 'transY'):
            jp.GetAttribute(f'limit:{ax}:physics:low').Set(1.0)
            jp.GetAttribute(f'limit:{ax}:physics:high').Set(-1.0)
        jp.GetAttribute('limit:transZ:physics:low').Set(0.0)
        jp.GetAttribute('limit:transZ:physics:high').Set(0.004)
        for ax in ('rotX', 'rotY', 'rotZ'):
            jp.GetAttribute(f'limit:{ax}:physics:low').Set(-2.0)
            jp.GetAttribute(f'limit:{ax}:physics:high').Set(2.0)
        for ax, k, d in (('transZ', 20000.0, 200.0), ('rotX', 2000.0, 20.0), ('rotY', 2000.0, 20.0), ('rotZ', 2000.0, 20.0)):
            dr = UsdPhysics.DriveAPI.Apply(jp, ax)
            dr.CreateStiffnessAttr(k)
            dr.CreateDampingAttr(d)
        j = UsdPhysics.Joint(jp)
        j.CreateBody0Rel().SetTargets([Sdf.Path(f'{ROBOT}/ur_tool0')])
        j.CreateLocalPos0Attr(Gf.Vec3f(sx, sy, TOOL_LEN))
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateBody1Rel().SetTargets([Sdf.Path(f'{ROBOT}/ur_wrist_3_link')])
        p_l = w3R.T @ (t0p + t0R @ np.array([sx, sy, TOOL_LEN]) - w3p)
        j.CreateLocalPos1Attr(Gf.Vec3f(*map(float, p_l)))
        qr = mat_q(w3R.T @ t0R)
        j.CreateLocalRot1Attr(Gf.Quatf(float(qr[0]), float(qr[1]), float(qr[2]), float(qr[3])))
        j.CreateExcludeFromArticulationAttr(True)
        j.CreateBreakForceAttr(3.4e38)
        j.CreateBreakTorqueAttr(3.4e38)
        jpaths.append(jp.GetPath())
    stage.GetPrimAtPath(SG).GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets(jpaths)

with Usd.EditContext(stage, stage.GetSessionLayer()):
    j = UsdPhysics.FixedJoint(stage.GetPrimAtPath(f'{ROBOT}/joints/d455_bracket_joint'))
    j.CreateBody0Rel().SetTargets([Sdf.Path(f'{ROBOT}/gripper_robotiq_base_link')])
    j.CreateLocalRot0Attr(Gf.Quatf(0, 0, 0, 1))
    j.CreateLocalPos0Attr(Gf.Vec3f(0.15, 0, 0))
    mount = UsdPhysics.FixedJoint(stage.GetPrimAtPath(f'{ROBOT}/joints/d455_mount_joint'))
    mount.CreateLocalRot0Attr(Gf.Quatf(0.9238795, 0, 0.3826834, 0))
    bracket = UsdGeom.Cube.Define(stage, f'{ROBOT}/gripper_robotiq_base_link/SuctionCameraBracket')
    bracket.CreateSizeAttr(1.0)
    bracket.AddTranslateOp().Set(Gf.Vec3d(0.075, 0, 0))
    bracket.AddScaleOp().Set(Gf.Vec3f(0.15, 0.018, 0.012))
    bracket.CreateDisplayColorAttr([Gf.Vec3f(0.25, 0.25, 0.27)])
    UsdPhysics.CollisionAPI.Apply(bracket.GetPrim())
    housing = UsdGeom.Cube.Define(stage, f'{ROBOT}/d455_mount_link/WristD455/RSD455/CollisionHousing')
    housing.CreateSizeAttr(1.0)
    housing.AddScaleOp().Set(Gf.Vec3f(0.0265, 0.1245, 0.0295))
    housing.CreateVisibilityAttr().Set('invisible')
    UsdPhysics.CollisionAPI.Apply(housing.GetPrim())

world.reset()

from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
from isaacsim.robot.surface_gripper import GripperView  # noqa: E402
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver, interface_config_loader  # noqa: E402

roots = [p for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT)) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
art = Articulation(str(roots[0].GetPath()))
dof = list(art.dof_names)
wheel_idx = np.array([dof.index(w) for w in RIDGEBACK_WHEEL_NAMES], np.int32)
lcfg = interface_config_loader.load_supported_motion_policy_config('UR10e', 'RMPflow')
ik = LulaKinematicsSolver(lcfg['robot_description_path'], lcfg['urdf_path'])
arm_idx = np.array([dof.index('ur_' + n) for n in ik.get_joint_names()], np.int32)
lo, hi = art.get_dof_limits()
LIM = np.column_stack((lo.numpy()[0], hi.numpy()[0]))[arm_idx]
gv = GripperView(paths=SG)
gv.set_surface_gripper_properties(max_grip_distance=[0.012], coaxial_force_limit=[args.coaxial_limit],
                                  shear_force_limit=[args.shear_limit], retry_interval=[0.5])

stock_prims = {}
for path in stock0:
    rb = SingleRigidPrim(path)
    rb.initialize()
    stock_prims[path] = rb

PHYS_DT = world.get_physics_dt()
log(f'DOF {len(dof)} · 팔 {arm_idx.tolist()} · 바퀴 {wheel_idx.tolist()} · physics_dt {PHYS_DT:.5f}')


def q_arm():
    return art.get_dof_positions(dof_indices=arm_idx).numpy()[0].astype(float)


def body_pose(path):
    return world_pose(stage, path)


def tilt_deg(q):
    return math.degrees(math.acos(np.clip(qmat(q)[2, 2], -1, 1)))


def tcp_world():
    p, q = body_pose(f'{ROBOT}/ur_tool0')
    R = qmat(q)
    return p + R[:, 2] * TOOL_LEN, R


def fk_tcp(q):
    p, r = ik.compute_forward_kinematics('tool0', np.asarray(q, float))
    r = np.asarray(r, float)
    return np.asarray(p, float) + r[:, 2] * TOOL_LEN, r


def solve_tcp(p_des, R_des, seeds):
    p_tool = p_des - R_des[:, 2] * TOOL_LEN
    best = None
    for sd in seeds:
        sol, ok = ik.compute_inverse_kinematics('tool0', p_tool, mat_q(R_des), warm_start=np.asarray(sd, float),
                                                position_tolerance=0.002, orientation_tolerance=0.02)
        if ok and np.all(sol >= LIM[:, 0]) and np.all(sol <= LIM[:, 1]):
            sol = np.asarray(sol, float)
            if best is None or np.max(np.abs(sol - seeds[0])) < np.max(np.abs(best - seeds[0])):
                best = sol
    return best


def min_jerk(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


HOME = np.deg2rad([0, -95, 130, 55, 90, 0])
SLOW_STEPS = {'approach', 'tray_down', 'front_down', 'tray_hover', 'front_hover',
              'compact_approach', 'compact_down', 'approach_tray', 'slot_down'}
SLOW_JOINT = {'pre_pick_high', 'to_tray_high'}
# Steps that end in light contact with neighbor boxes / walls (descent, slide, compact shift).
# A moderate stall (friction against a neighbor) is normal there, so do not abort on it.
CONTACT_OK_STEPS = {'tray_down', 'tray_slide', 'front_down', 'compact_down', 'compact_shift',
                    'approach_tray', 'compact_approach', 'slot_down'}
CONTACT_STALL_LIMIT_M = 0.10
CONTACT_LAG_M = 0.004  # TCP lags the commanded point by this much => contact, stop (lower = gentler)
COMPACT_PUSH_OVER_M = 0.008  # push this far past the -Y target; contact stops the box

R_DOWN = np.column_stack([[0, 1.0, 0], [1.0, 0, 0], [0, 0, -1.0]])
FRONT_SEEDS = [np.deg2rad([22, -65, 68, 87, 90, -22])]
REAR_SEEDS = []
for _w in (0, 90, -90, 180):
    FRONT_SEEDS += [np.deg2rad([0, -75, 95, -110, -90, _w]), np.deg2rad([20, -70, 80, -100, -90, _w])]
    for _j1 in (160, 180, -160, 140):
        REAR_SEEDS += [np.deg2rad([_j1, -65, 95, 60, 90, _w]), np.deg2rad([_j1, -75, 100, -110, -90, _w])]


def ik_at(p, R, extra):
    bp = seq.arm_base()
    ik.set_robot_base_pose(bp[0], bp[1])
    return solve_tcp(np.asarray(p, float), R, [q_arm()] + list(extra))


def tray_top_world():
    cp, cq = body_pose(f'{ROBOT}/chassis_link')
    return cp + qmat(cq) @ TRAY_REL


def mid_mount_pose():
    pos, q = world_pose(stage, f'{ROBOT}/mid_mount')
    R = qmat(q)
    floor_local = float((R.T @ (tray_top_world() - pos))[2])
    return pos, R, floor_local


def local_tray_point_to_world(x_m, y_m, z_local):
    pos, R, _ = mid_mount_pose()
    return pos + R @ np.array([float(x_m), float(y_m), float(z_local)], float)


class Seq:
    def __init__(self):
        self.t = 0.0
        self.steps = []
        self.i = -1
        self.st = None
        self.q_cmd = None
        self.done = False
        self.fail = None
        self.events = []
        self.rows = []
        self.last_log = -1.0
        self.wheel = np.zeros(4)

    def load(self, steps):
        self.steps = list(steps)
        self.i = -1
        self.st = None
        self.done = False

    def ev(self, msg, **kw):
        step_name = self.steps[self.i]['name'] if 0 <= self.i < len(self.steps) else '-'
        e = {'t': round(self.t, 3), 'step': step_name, 'msg': msg, **kw}
        self.events.append(e)
        log(f't={self.t:7.2f} [{e["step"]}] {msg} {kw if kw else ""} joints_deg={np.round(np.degrees(q_arm()), 1).tolist()}')

    def arm_base(self):
        return body_pose(f'{ROBOT}/ur_base_link')

    def start(self, s):
        k = s['kind']
        self.st = {'t0': self.t}
        if self.q_cmd is None:
            self.q_cmd = q_arm()
        if k in ('cart', 'cart_rel'):
            bp = self.arm_base()
            ik.set_robot_base_pose(bp[0], bp[1])
            p0, R0 = fk_tcp(self.q_cmd)
            if k == 'cart_rel':
                p1, R1 = p0 + np.asarray(s['d'], float), R0
            else:
                p1, R1 = s['target']()
            dist = float(np.linalg.norm(p1 - p0))
            kk = args.contact_speed if s['name'] in SLOW_STEPS else args.speed
            T = max(0.6 / kk, 1.875 * dist / (s.get('v', 0.15) * kk))
            self.st.update(p0=p0, R0=R0, p1=p1, R1=R1, T=T, q=self.q_cmd.copy())
        elif k == 'call':
            s['fn']()
        elif k == 'joint':
            q1 = s['q']() if callable(s['q']) else np.asarray(s['q'], float)
            if q1 is None:
                self.fail = f'{s["name"]}: IK 해 없음'
                return
            kk = args.contact_speed if s['name'] in SLOW_JOINT else args.speed
            T = max(1.0 / kk, 1.875 * float(np.max(np.abs(q1 - self.q_cmd))) / (s.get('w', 0.6) * kk))
            self.st.update(q0=self.q_cmd.copy(), q1=q1, T=T)
        elif k == 'continuous_arc':
            bp = self.arm_base()
            ik.set_robot_base_pose(bp[0], bp[1])
            p0, R0 = fk_tcp(self.q_cmd)
            cp, cq = body_pose(f'{ROBOT}/chassis_link')
            a0 = math.atan2(p0[1] - bp[0][1], p0[0] - bp[0][0])
            goal = yaw_of(cq)
            da = (goal - a0 + math.pi) % (2 * math.pi) - math.pi
            r0 = float(np.linalg.norm(p0[:2] - bp[0][:2]))
            radius1 = float(s.get('radius1', 0.56))
            z1 = float(s['z1'])
            length = max(0.1, abs(da) * (r0 + radius1) / 2 + abs(radius1 - r0))
            self.st.update(base=bp[0].copy(), p0=p0, R0=R0, angle0=a0, delta=da,
                           radius0=r0, radius1=radius1, z1=z1,
                           T=1.875 * length / (0.15 * args.speed), q=self.q_cmd.copy())
        elif k == 'observe':
            self.st['observed'] = False
        elif k in ('drive', 'drive_pull'):
            if k == 'drive_pull':
                bp = self.arm_base()
                ik.set_robot_base_pose(bp[0], bp[1])
                tcp, R = fk_tcp(self.q_cmd)
                base_R = qmat(bp[1])
                self.st.update(pull_local=base_R.T @ (tcp - bp[0]), pull_R=base_R.T @ R,
                               pull_q=self.q_cmd.copy(), pull_duration=2.5)
            gx, gy, gyaw = s['goal']()
            self.st['drv'] = MecanumFormationDriver((gx, gy), gyaw, v_max=args.base_v, w_max=args.base_w,
                                                    kp_yaw=3.0, pos_tol_m=0.04, yaw_tol_rad=math.radians(3.0))
        self.ev('시작', T=round(self.st.get('T', 0), 2))

    @staticmethod
    def slerp_R(R0, R1, s):
        q0, q1 = mat_q(R0), mat_q(R1)
        if np.dot(q0, q1) < 0:
            q1 = -q1
        d = float(np.clip(np.dot(q0, q1), -1, 1))
        if d > 0.9995:
            q = q0 + s * (q1 - q0)
        else:
            th = math.acos(d)
            q = (math.sin((1 - s) * th) * q0 + math.sin(s * th) * q1) / math.sin(th)
        return qmat(q / np.linalg.norm(q))

    def step_cart(self, s):
        st = self.st
        a = min_jerk((self.t - st['t0']) / st['T'])
        p = st['p0'] + a * (st['p1'] - st['p0'])
        R = self.slerp_R(st['R0'], st['R1'], a)
        sol, ok = ik.compute_inverse_kinematics('tool0', p - R[:, 2] * TOOL_LEN, mat_q(R), warm_start=st['q'],
                                                position_tolerance=0.001, orientation_tolerance=0.01)
        if not ok or np.max(np.abs(np.asarray(sol) - st['q'])) > 0.2:
            self.fail = f'{s["name"]}: 직선 경로 IK 실패 a={a:.2f}'
            return False
        if s.get('contact_stop') and a > 0.15:
            lag = float(np.linalg.norm(tcp_world()[0] - p))
            if lag > CONTACT_LAG_M:
                self.ev('접촉 감지', lag_mm=round(lag * 1000, 1))
                return True  # keep last commanded q; stop pushing
        st['q'] = np.asarray(sol, float)
        self.q_cmd = st['q']
        return self.t - st['t0'] >= st['T'] + s.get('settle', 0.3)

    def step_continuous_arc(self, s):
        st = self.st
        a = min_jerk((self.t - st['t0']) / st['T'])
        th = st['angle0'] + a * st['delta']
        radius = st['radius0'] + a * (st['radius1'] - st['radius0'])
        p = np.array([st['base'][0] + radius * math.cos(th), st['base'][1] + radius * math.sin(th),
                      st['p0'][2] + a * (st['z1'] - st['p0'][2])])
        R = st['R0']
        sol, ok = ik.compute_inverse_kinematics('tool0', p - R[:, 2] * TOOL_LEN, mat_q(R), warm_start=st['q'],
                                                position_tolerance=0.001, orientation_tolerance=0.01)
        if not ok or np.max(np.abs(np.asarray(sol) - st['q'])) > 0.2:
            self.fail = f'{s["name"]}: IK 실패 a={a:.2f}'
            return False
        st['q'] = np.asarray(sol, float)
        self.q_cmd = st['q']
        return self.t - st['t0'] >= st['T'] + 0.3

    def tick(self, dt):
        self.t += dt
        if self.done or self.fail:
            art.set_dof_velocity_targets(np.zeros(4), dof_indices=wheel_idx)
            return
        if self.st is None:
            self.i += 1
            if self.i >= len(self.steps):
                self.done = True
                self.ev('시퀀스 완료')
                return
            self.start(self.steps[self.i])
            if self.fail:
                self.ev('실패', reason=self.fail)
                return
        s = self.steps[self.i]
        k = s['kind']
        fin = False
        self.wheel = np.zeros(4)
        if k in ('cart', 'cart_rel'):
            fin = self.step_cart(s)
        elif k == 'call':
            fin = True
        elif k == 'joint':
            st = self.st
            a = min_jerk((self.t - st['t0']) / st['T'])
            self.q_cmd = st['q0'] + a * (st['q1'] - st['q0'])
            fin = self.t - st['t0'] >= st['T'] + 0.3
        elif k == 'grip':
            if self.t - self.st['t0'] < dt * 1.5:
                gv.apply_gripper_action([1.0 if s['close'] else -1.0])
            status = str(gv.get_surface_gripper_status()[0])
            el = self.t - self.st['t0']
            if s['close'] and status in ('2', 'Closed') and el > 0.3:
                fin = True
                objs = gv.get_gripped_objects()[0]
                self.ev('흡착 완료', status=status, objs=objs)
            elif not s['close'] and status in ('0', 'Open') and el > 0.3:
                fin = True
                self.ev('해제 완료', status=status)
            elif el > s.get('timeout', 3.0):
                self.fail = f'{s["name"]}: 그리퍼 상태 {status}'
        elif k == 'wait':
            fin = self.t - self.st['t0'] >= s['T']
        elif k == 'observe':
            fin = self.st['observed']
        elif k == 'continuous_arc':
            fin = self.step_continuous_arc(s)
        elif k in ('drive', 'drive_pull'):
            if k == 'drive_pull':
                st = self.st
                bp_arm = self.arm_base()
                base_R = qmat(bp_arm[1])
                ik.set_robot_base_pose(bp_arm[0], bp_arm[1])
                a = min_jerk((self.t - st['t0']) / st['pull_duration'])
                pos = bp_arm[0] + base_R @ (st['pull_local'] + np.array([-0.10 * a, 0.0, 0.0]))
                R = base_R @ st['pull_R']
                sol, ok = ik.compute_inverse_kinematics('tool0', pos - R[:, 2] * TOOL_LEN, mat_q(R),
                                                        warm_start=st['pull_q'], position_tolerance=0.001, orientation_tolerance=0.01)
                if not ok or np.max(np.abs(np.asarray(sol) - st['pull_q'])) > 0.2:
                    self.fail = '후진 중 수평 당기기 IK 실패'
                else:
                    st['pull_q'] = np.asarray(sol, float)
                    self.q_cmd = st['pull_q']
            bp = body_pose(f'{ROBOT}/chassis_link')
            if s.get('safe_tray'):
                r_ = max(0.05, min(1.0, (self.t - self.st['t0']) / 1.5))
                self.st['drv'].v_max = min(0.35, args.base_v * args.speed) * r_
                self.st['drv'].w_max = min(0.30, args.base_w * args.speed) * r_
            elif s.get('corridor_tray'):
                r_ = max(0.05, min(1.0, (self.t - self.st['t0']) / 2.0))
                self.st['drv'].v_max = min(0.75, args.base_v * args.speed) * r_
                self.st['drv'].w_max = min(0.35, args.base_w * args.speed) * r_
            else:
                r_ = max(0.05, min(1.0, (self.t - self.st['t0']) / (2.5 / args.speed)))
                self.st['drv'].v_max = args.base_v * args.speed * r_
                self.st['drv'].w_max = args.base_w * args.speed * r_
            w, arrived, pe, ye = self.st['drv'].compute(bp[0][:2], yaw_of(bp[1]))
            self.wheel = w
            if arrived:
                self.st.setdefault('arr', self.t)
            fin = arrived and self.t - self.st['arr'] > 0.4 and (k != 'drive_pull' or self.t - self.st['t0'] >= self.st['pull_duration'])
            if self.t - self.st['t0'] > s.get('timeout', 120):
                self.fail = f'{s["name"]}: 주행 시간 초과 pos_err={pe:.3f} yaw_err={math.degrees(ye):.1f}'
        art.set_dof_position_targets(self.q_cmd, dof_indices=arm_idx)
        art.set_dof_velocity_targets(self.wheel, dof_indices=wheel_idx)
        if 'check' in s and not self.fail:
            err = s['check']()
            if err:
                self.fail = f'{s["name"]}: {err}'
        if self.fail:
            self.ev('실패', reason=self.fail)
            return
        if fin:
            if k in ('cart', 'cart_rel'):
                tp, _ = tcp_world()
                e = float(np.linalg.norm(tp - self.st['p1']))
                self.ev('완료', tcp_err_mm=round(e * 1000, 1))
                lim = CONTACT_STALL_LIMIT_M if s['name'] in CONTACT_OK_STEPS else 0.04
                if e > 0.04 and s['name'] in CONTACT_OK_STEPS:
                    self.ev('접촉 정지 허용', stall_mm=round(e * 1000, 1))
                if e > lim:
                    self.fail = f'{s["name"]}: TCP 미도달 {e * 100:.1f} cm'
                    self.ev('실패', reason=self.fail)
                    return
            else:
                self.ev('완료')
            self.st = None


seq = Seq()
state = {
    'grip_rel': None,
    'active_box_path': None,
    'max_slip': 0.0,
    'max_rel_deg': 0.0,
    'status_flicker': 0,
    'aim': np.array(FIRST_CENTER[:2], float),
    'box_top0': float(shelf_catalog[FIRST_KIND][0]['top_z']),
    'target_size': np.array(shelf_catalog[FIRST_KIND][0]['size'], float),
    'station': np.array(FIRST_CENTER[:2], float),
    'dock': DOCK.copy(),
    'expected_box_path': None,
    'last_scan': None,
    'scan_count': 0,
    'delivered_boxes': [],
}


def active_box_pose():
    rb = stock_prims[state['active_box_path']]
    p, q = rb.get_world_pose()
    return np.asarray(p, float), np.asarray(q, float)


def lock_gripped_box():
    objs = gv.get_gripped_objects()[0]
    if not objs:
        seq.fail = '흡착 대상 객체 없음'
        return
    path = str(objs[0])
    if path not in stock_prims:
        seq.fail = f'미등록 흡착 객체: {path}'
        return
    state['active_box_path'] = path
    bp, bq = active_box_pose()
    tp, tR = tcp_world()
    state['grip_rel'] = (tR.T @ (bp - tp), qmat(bq).T @ tR)


def unlock_box():
    state['grip_rel'] = None


def check_hold():
    if state['grip_rel'] is None or state['active_box_path'] is None:
        return None
    bp, bq = active_box_pose()
    tp, tR = tcp_world()
    d = float(np.linalg.norm(tR.T @ (bp - tp) - state['grip_rel'][0]))
    Rrel = qmat(bq).T @ tR
    ang = math.degrees(math.acos(np.clip((np.trace(Rrel @ state['grip_rel'][1].T) - 1) / 2, -1, 1)))
    state['max_slip'] = max(state['max_slip'], d)
    state['max_rel_deg'] = max(state['max_rel_deg'], ang)
    if str(gv.get_surface_gripper_status()[0]) not in ('2', 'Closed'):
        state['status_flicker'] += 1
    if d > 0.05:
        return f'박스 상대 이동 {d * 100:.1f} cm (낙하/이탈)'
    return None


def rotate_j1_to_tray():
    q = q_arm()
    base = seq.arm_base()[0]
    tcp, _ = tcp_world()
    tray = tray_top_world()
    a0 = math.atan2(tcp[1] - base[1], tcp[0] - base[0])
    a1 = math.atan2(tray[1] - base[1], tray[0] - base[0])
    delta = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    candidates = [q[0] + delta + 2 * math.pi * k for k in (-1, 0, 1)]
    candidates = [v for v in candidates if LIM[0, 0] <= v <= LIM[0, 1]]
    if not candidates:
        return None
    # The tray is directly behind the arm (delta ~ +-180 deg), so the shortest direction flips on
    # tiny pose noise and the arm sometimes swung the long way around. Prefer the +J1 side
    # (the validated direction, same side as the tray camera pose) whenever it is near-tied.
    positive = [v for v in candidates if v - q[0] > 0 and v - q[0] <= math.pi + math.radians(15)]
    if positive and abs(abs(delta) - math.pi) < math.radians(15):
        q[0] = min(positive, key=lambda v: v - q[0])
    else:
        q[0] = min(candidates, key=lambda v: abs(v - q[0]))
    return q


def orient_box_for_slot():
    q = q_arm()
    candidates = [q[-1] + sign * math.pi / 2 for sign in (-1, 1)]
    candidates = [v for v in candidates if LIM[-1, 0] <= v <= LIM[-1, 1]]
    if not candidates:
        return None
    q[-1] = min(candidates, key=lambda v: abs(v))
    return q


def front_observation_q():
    cam_path = f'{ROBOT}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
    cp, cq = world_pose(stage, cam_path)
    tp, tR = tcp_world()
    rel_p = tR.T @ (cp - tp)
    rel_R = tR.T @ qmat(cq)
    desired = np.column_stack(([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]))
    tool_R = desired @ rel_R.T
    camera_p = np.array([state['station'][0] + 0.78, state['station'][1], 0.83])
    return ik_at(camera_p - tool_R @ rel_p, tool_R, FRONT_SEEDS)


def vertical_tray_camera_q():
    cam_path = f'{ROBOT}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
    cp, cq = world_pose(stage, cam_path)
    tp, tool_R0 = tcp_world()
    rel_p = tool_R0.T @ (cp - tp)
    rel_R = tool_R0.T @ qmat(cq)
    _, mid_q = world_pose(stage, f'{ROBOT}/mid_mount')
    desired_cam_R = ROT(yaw_of(mid_q))
    desired_tool_R = desired_cam_R @ rel_R.T
    camera_pos = tray_top_world() + np.array([0.0, 0.0, 1.0])
    solution = ik_at(camera_pos - desired_tool_R @ rel_p, desired_tool_R, REAR_SEEDS)
    if solution is not None and solution[-1] > math.pi and solution[-1] - 2 * math.pi >= LIM[-1, 0]:
        solution = np.array(solution, copy=True)
        solution[-1] -= 2 * math.pi
    return solution


def clearance_above_start():
    p, R = tcp_world()
    return np.array([p[0], p[1], max(p[2], state['box_top0'] + 0.15)]), R


def check_tray_visibility(depth, cpos, cam_rot, fx, fy, pp, pr, floor_local):
    h, w = depth.shape
    pts_local = []
    for x in np.linspace(TRAY_X[0] + 0.03, TRAY_X[1] - 0.03, 5):
        for y in np.linspace(TRAY_Y[0] + 0.04, TRAY_Y[1] - 0.04, 7):
            pts_local.append([x, y, floor_local + 0.30])
    pts_world = pp + np.asarray(pts_local) @ pr.T
    cam_pts = (pts_world - cpos) @ cam_rot
    visible = 0
    for cx, cy, cz in cam_pts:
        if cz >= -0.2:
            continue
        u = int(round((w - 1) / 2 + fx * cx / (-cz)))
        v = int(round((h - 1) / 2 - fy * cy / (-cz)))
        if 0 <= u < w and 0 <= v < h and np.isfinite(depth[v, u]):
            # Ensure arm is not hovering immediately beneath camera occluding tray.
            if depth[v, u] > 0.55:
                visible += 1
    return visible >= int(0.9 * len(pts_local))


def on_physics(step):
    try:
        seq.tick(float(step))
    except Exception as exc:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        seq.fail = f'예외 {exc}'


world.add_physics_callback('suction_seq', on_physics)

shot_ok = False
if args.gif_dir and not args.no_render:
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    Path(args.gif_dir).mkdir(parents=True, exist_ok=True)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        cam = UsdGeom.Camera.Define(stage, '/World/ShotCam')
        cam.CreateFocalLengthAttr(32.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))
    vp = get_active_viewport()
    vp.camera_path = '/World/ShotCam'
    shot_ok = True


def look_at(eye, target):
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, np.array([0.0, 0.0, 1.0]))
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    m = Gf.Matrix4d(1.0)
    for i, v in enumerate((r, u, -f)):
        m.SetRow(i, Gf.Vec4d(*map(float, v), 0))
    m.SetRow(3, Gf.Vec4d(*map(float, eye), 1))
    return m


_gif_eye = [None]


def take_gif_frame(idx):
    cp, _ = body_pose(f'{ROBOT}/chassis_link')
    target = cp + np.array([-0.2, 0.0, 0.65])
    if _gif_eye[0] is None:
        _gif_eye[0] = target + np.array([2.2, 2.5, 1.6])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        xf = UsdGeom.Xformable(stage.GetPrimAtPath('/World/ShotCam'))
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(look_at(_gif_eye[0], target))
    for _ in range(3):
        app.update()
    capture_viewport_to_file(vp, str(Path(args.gif_dir) / f'f{idx:04d}.png'))
    for _ in range(3):
        app.update()


cam_path = f'{ROBOT}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
product = rep.create.render_product(cam_path, (640, 403))
rgb_ann = rep.AnnotatorRegistry.get_annotator('rgb')
depth_ann = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
rgb_ann.attach(product)
depth_ann.attach(product)

if not args.headless:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=np.array([DOCK[0] + 1.9, DOCK[1] + 2.4, 2.1]), target=np.array([DOCK[0], DOCK[1], 0.85]))

world.play()
wall0 = time.time()
step_counter = 0
gif_t = -1e9
gif_n = 0
watch_hit = {}
trace_rows = []


def handle_observe(phase):
    _n_obs = max(10, int(round(0.17 / max(1e-4, PHYS_DT))))
    for _ in range(_n_obs):
        world.step(render=True)
    image = np.asarray(rgb_ann.get_data())
    d = np.asarray(depth_ann.get_data())
    cpos, cq = world_pose(stage, cam_path)
    cam_rot = qmat(cq)
    sensor = UsdGeom.Camera(stage.GetPrimAtPath(cam_path))
    fx = 640 * float(sensor.GetFocalLengthAttr().Get()) / float(sensor.GetHorizontalApertureAttr().Get())
    if image.ndim != 3 or d.ndim != 2 or not np.isfinite(d).any():
        seq.fail = f'{phase}: invalid camera image'
        return
    if phase == 'tray_scan':
        state['scan_count'] += 1
        tag = f'tray_scan_{state["scan_count"]:02d}'
        cv2.imwrite(str(OUT / f'{tag}.png'), cv2.cvtColor(image[:, :, :3], cv2.COLOR_RGB2BGR))
        np.save(OUT / f'{tag}_depth.npy', d)
        pp, pr, floor_local = mid_mount_pose()
        complete = check_tray_visibility(d, cpos, cam_rot, fx, fx, pp, pr, floor_local)
        found = scan_tray(d, cpos, cam_rot, fx, fx, pp, pr, floor_local, rgb=image[:, :, :3])
        (OUT / f'{tag}.json').write_text(json.dumps({'complete': complete, 'boxes': found}, indent=2))
        log(f'{tag} complete={complete} boxes={found}')
        state['last_scan'] = {'complete': complete, 'boxes': found}
        seq.st['observed'] = True
        return

    cv2.imwrite(str(OUT / f'{phase}.png'), cv2.cvtColor(image[:, :, :3], cv2.COLOR_RGB2BGR))
    size = (state['target_size'][1], state['target_size'][2]) if phase == 'front_cv' else state['target_size'][:2]
    candidates = detect_horizontal_box(d, cpos, cam_rot, fx, fx, size, plane_axis=0 if phase == 'front_cv' else 2)
    if phase == 'front_cv':
        expected = np.array([state['station'][0] + state['target_size'][0] / 2, state['station'][1], state['box_top0'] - state['target_size'][2] / 2])
    else:
        expected = np.array([state['aim'][0], state['aim'][1], state['box_top0']])
    candidates = [c for c in candidates if np.linalg.norm(np.asarray(c['center_world_m']) - expected) < 0.25]
    candidates.sort(key=lambda c: np.linalg.norm(np.asarray(c['center_world_m']) - expected))
    log(f'{phase}: candidates={candidates[:2]}')
    if not candidates:
        seq.fail = f'{phase}: no valid RGB-D box detection'
        return
    point = np.array(candidates[0]['center_world_m'])
    if phase == 'front_cv':
        state['aim'] = point[:2] + np.array([-state['target_size'][0] / 2, 0.0])
        state['box_top0'] = float(point[2] + state['target_size'][2] / 2)
    else:
        state['aim'] = point[:2]
        state['box_top0'] = float(point[2])
    seq.st['observed'] = True


def run_steps(steps):
    global step_counter, gif_t, gif_n
    seq.load(steps)
    _render_every = max(1, int(round(1.0 / (30.0 * max(1e-4, PHYS_DT)))))
    _cam_every = max(10, int(round(0.5 / max(1e-4, PHYS_DT))))
    while app.is_running() and not seq.done and not seq.fail and seq.t < args.max_sim:
        world.step(render=(not args.no_render and step_counter % _render_every == 0))
        step_counter += 1
        if not args.headless and step_counter % _cam_every == 0:
            position, _ = body_pose(f'{ROBOT}/chassis_link')
            set_camera_view(eye=position + np.array([1.8, 2.4, 1.8]), target=position + np.array([0.0, 0.0, 0.7]))
        if seq.st is not None and 0 <= seq.i < len(seq.steps) and seq.steps[seq.i]['kind'] == 'observe' and not seq.st['observed']:
            handle_observe(seq.steps[seq.i]['name'])
        if seq.t - seq.last_log >= 1.0 / 30.0 - 1e-9:
            seq.last_log = seq.t
            cp, cq = body_pose(f'{ROBOT}/chassis_link')
            tp, _ = tcp_world()
            row = {
                't': round(seq.t, 4),
                'step': seq.steps[seq.i]['name'] if 0 <= seq.i < len(seq.steps) else 'end',
                'base_x': cp[0], 'base_y': cp[1], 'base_yaw_deg': math.degrees(yaw_of(cq)),
                'tcp_x': tp[0], 'tcp_y': tp[1], 'tcp_z': tp[2],
                'grip_status': str(gv.get_surface_gripper_status()[0]),
                **{f'joint{i+1}_deg': math.degrees(q) for i, q in enumerate(q_arm())},
            }
            trace_rows.append(row)
        if shot_ok and seq.t - gif_t >= args.gif_dt:
            gif_t = seq.t
            gif_n += 1
            take_gif_frame(gif_n)

    if seq.fail:
        for nm, rb in stock_prims.items():
            if "1_1_" in nm:
                bp, bq = rb.get_world_pose()
                log(f"DIAG {nm.rsplit('/',1)[-1]} pos={np.round(bp,4).tolist()} tilt={round(tilt_deg(bq),2)}")
        for lnk in ("chassis_link", "mid_mount", "ur_base_link", "ur_upper_arm_link", "ur_forearm_link", "ur_wrist_1_link", "ur_wrist_2_link", "ur_wrist_3_link", "ur_tool0", "d455_mount_link"):
            lp, _ = world_pose(stage, f"{ROBOT}/{lnk}")
            log(f"DIAG LINK {lnk} pos={np.round(lp,4).tolist()}")
        raise WorkflowError(seq.fail)

    if not seq.done:
        raise WorkflowError(f'시뮬레이션 시간 초과 (t={seq.t:.1f}s)')


class IsaacBackend:
    compacts_after_dock = True
    compaction_tolerance_m = 0.008

    def __init__(self):
        self.trip_index = 0
        self.tray_has_boxes = False
        self.last_dock = DOCK.copy()
        self.arm_in_front = True

    def scan_tray(self):
        steps = []
        if self.arm_in_front:
            steps.append({'name': 'arm_home_for_scan', 'kind': 'joint', 'q': HOME, 'w': 0.8})
        steps.append({'name': 'vertical_tray_camera', 'kind': 'joint', 'q': vertical_tray_camera_q, 'w': 0.7})
        steps.append({'name': 'tray_scan', 'kind': 'observe'})
        run_steps(steps)
        self.arm_in_front = False
        scan = state['last_scan']
        self.tray_has_boxes = bool(scan['boxes'])
        return scan

    def move_in_tray(self, source, target):
        kind = source['kind']
        box_h = BOX[kind][2]
        _, _, floor_local = mid_mount_pose()
        src_z = float(source.get('top_z_m', floor_local + box_h))
        goal_z = floor_local + box_h

        def src_pos(h):
            return local_tray_point_to_world(source['x_m'], source['y_m'], src_z + h), R_DOWN

        def dst_pos(h):
            return local_tray_point_to_world(target['target_x_m'], target['target_y_m'], goal_z + h), R_DOWN

        def push_pos(h):
            # Slide toward the packed (-Y) side, PUSH_OVER_M past the target: the box stops by
            # touching the wall / neighbor (stall is tolerated) instead of at an exact coordinate.
            ty = min(target['target_y_m'], float(source['y_m'])) - COMPACT_PUSH_OVER_M
            return local_tray_point_to_world(float(source['x_m']), ty, goal_z + h), R_DOWN

        steps = [
            {'name': 'compact_pre', 'kind': 'cart', 'target': lambda: src_pos(0.12), 'v': 0.10},
            {'name': 'compact_approach', 'kind': 'cart', 'target': lambda: src_pos(0.002), 'v': 0.04},
            {'name': 'suction_on_compact', 'kind': 'grip', 'close': True, 'timeout': 3.0},
            {'name': 'lock_compact', 'kind': 'call', 'fn': lock_gripped_box},
            {'name': 'compact_lift', 'kind': 'cart_rel', 'd': [0, 0, 0.04], 'v': 0.08, 'check': check_hold},
            {'name': 'compact_shift', 'kind': 'cart', 'target': lambda: push_pos(0.04), 'v': 0.02, 'contact_stop': True, 'check': check_hold},
            {'name': 'compact_down', 'kind': 'cart_rel', 'd': [0, 0, -0.032], 'v': 0.02, 'contact_stop': True, 'check': check_hold},
            {'name': 'suction_off_compact', 'kind': 'grip', 'close': False, 'timeout': 2.0},
            {'name': 'unlock_compact', 'kind': 'call', 'fn': unlock_box},
            {'name': 'compact_settle', 'kind': 'wait', 'T': 1.0},
            {'name': 'compact_retreat', 'kind': 'cart_rel', 'd': [0, 0, 0.20], 'v': 0.15},
        ]
        run_steps(steps)
        self.arm_in_front = False

    def collect_and_place(self, kind, placement, expected_kinds=None, incoming_id=None):
        item = next((b for b in shelf_catalog[kind] if not b['used']), None)
        if item is None:
            raise WorkflowError(f'선반에 남은 {kind} 박스 없음')
        item['used'] = True
        state['station'] = item['center'][:2].copy()
        state['aim'] = item['center'][:2].copy()
        state['box_top0'] = float(item['top_z'])
        state['target_size'] = item['size'].copy()
        state['expected_box_path'] = item['path']
        dock = np.array([item['center'][0] + ARM_OFF + args.reach, item['center'][1]])
        state['dock'] = dock
        self.last_dock = dock.copy()
        box_h = BOX[kind][2]

        def slot_target(h):
            _, _, floor_local = mid_mount_pose()
            return local_tray_point_to_world(placement.center_x_m, placement.center_y_m, floor_local + box_h + h), tcp_world()[1]

        # 1) 새 박스 앞 정면 확인 -> 2) 선반 앞 접근(dock)
        run_steps([
            {'name': 'arm_home', 'kind': 'joint', 'q': HOME, 'w': 0.8},
            {'name': 'dock_far', 'kind': 'drive', 'goal': lambda: (dock[0] + 0.35, dock[1], YAW_W), 'timeout': 90, 'safe_tray': self.tray_has_boxes},
            {'name': 'front_observation', 'kind': 'joint', 'q': front_observation_q, 'w': 0.6},
            {'name': 'front_cv', 'kind': 'observe'},
            {'name': 'dock', 'kind': 'drive', 'goal': lambda: (dock[0], dock[1], YAW_W), 'timeout': 60, 'safe_tray': self.tray_has_boxes},
        ])
        self.arm_in_front = True

        # 3) 트레이에 물품을 보관했다면 CV로 확인하고 박스들을 -Y 구석으로 최대한 옮기기
        if expected_kinds:
            log(f"트레이 보관 물품 확인 및 구석 정리 시작 (기존={expected_kinds}, 신규={kind})")
            placement = compact_for_incoming(self, expected_kinds, incoming_id or f'incoming-{kind}', kind)
            log(f"트레이 정리 완료 -> 신규 슬롯 y={placement.center_y_m:.3f}")
            run_steps([
                {'name': 'arm_home_post_compact', 'kind': 'joint', 'q': HOME, 'w': 0.8},
                {'name': 'pre_top_safe', 'kind': 'joint', 'q': lambda: ik_at([dock[0] - ARM_OFF - 0.35, state['aim'][1], state['box_top0'] + 0.16], R_DOWN, FRONT_SEEDS), 'w': 0.7},
            ])
            self.arm_in_front = True

        # 4) 잡을 박스 상공에서 확인(top_cv) -> 흡착 -> 트레이 빈 공간 적재
        steps = [
            {'name': 'raise_clearance', 'kind': 'cart', 'target': clearance_above_start, 'v': 0.15},
            {'name': 'pre_top', 'kind': 'cart', 'target': lambda: (np.array([state['aim'][0], state['aim'][1], state['box_top0'] + 0.15]), R_DOWN), 'v': 0.15},
            {'name': 'top_cv', 'kind': 'observe'},
            {'name': 'approach', 'kind': 'cart', 'target': lambda: (np.array([state['aim'][0], state['aim'][1], state['box_top0'] + 0.002]), R_DOWN), 'v': 0.10},
            {'name': 'suction_on', 'kind': 'grip', 'close': True, 'timeout': 3.0},
            {'name': 'lock', 'kind': 'call', 'fn': lock_gripped_box},
            {'name': 'lift', 'kind': 'cart_rel', 'd': [0, 0, 0.15], 'v': 0.08, 'check': check_hold},
            {'name': 'back_off_with_box', 'kind': 'drive_pull', 'goal': lambda: (dock[0] + 0.7, dock[1], YAW_W), 'check': check_hold},
            {'name': 'rotate_to_tray', 'kind': 'joint', 'q': rotate_j1_to_tray, 'w': 0.5, 'check': check_hold},
        ]
        if kind == 'L':
            steps.append({'name': 'align_box_to_slot', 'kind': 'joint', 'q': orient_box_for_slot, 'w': 0.8, 'check': check_hold})
        def slot_target_y(y_m, h):
            _, _, floor_local = mid_mount_pose()
            return local_tray_point_to_world(placement.center_x_m, y_m, floor_local + box_h + h), tcp_world()[1]

        if self.tray_has_boxes:
            steps.append({'name': 'clear_lift', 'kind': 'cart_rel', 'd': [0, 0, 0.20], 'v': 0.08, 'check': check_hold})
            # Approach toward +Y side of slot first when placing S so it cannot clip a taller neighbor top edge.
            entry_y = min(TRAY_Y[1] - BOX[kind][1] / 2 - 0.004, placement.center_y_m + (0.030 if kind == 'S' else 0.0))
            steps.append({'name': 'over_slot', 'kind': 'cart', 'target': lambda y=entry_y: slot_target_y(y, 0.35), 'v': 0.08, 'check': check_hold})
            if abs(entry_y - placement.center_y_m) > 0.005:
                steps.append({'name': 'tray_hover', 'kind': 'cart', 'target': lambda y=entry_y: slot_target_y(y, 0.12), 'v': 0.08, 'check': check_hold})
                steps.append({'name': 'tray_slide', 'kind': 'cart', 'target': lambda: slot_target(0.12), 'v': 0.03, 'contact_stop': True, 'check': check_hold})
            else:
                steps.append({'name': 'tray_hover', 'kind': 'cart', 'target': lambda: slot_target(0.15), 'v': 0.08, 'check': check_hold})
        else:
            steps.append({'name': 'tray_hover', 'kind': 'cart', 'target': lambda: slot_target(0.15), 'v': 0.08, 'check': check_hold})
        steps.extend([
            {'name': 'tray_down', 'kind': 'cart', 'target': lambda: slot_target(0.008), 'v': 0.03, 'contact_stop': True, 'check': check_hold},
            {'name': 'suction_off', 'kind': 'grip', 'close': False, 'timeout': 2.0},
            {'name': 'unlock', 'kind': 'call', 'fn': unlock_box},
            {'name': 'release_settle', 'kind': 'wait', 'T': 1.0},
            {'name': 'retreat_up', 'kind': 'cart_rel', 'd': [0, 0, 0.25], 'v': 0.15},
        ])
        run_steps(steps)
        self.tray_has_boxes = True
        self.arm_in_front = False

    def deliver_tray(self, expected_kinds):
        slots = worker_slots_by_trip[self.trip_index]
        if Counter(s.kind for s in slots) != Counter(expected_kinds):
            raise WorkflowError('작업자 트레이 슬롯 수량 불일치')

        dock_x = float(self.last_dock[0])
        run_steps([
            {'name': 'arm_home_drive', 'kind': 'joint', 'q': HOME, 'w': 0.8},
            {'name': 'pull_clear_shelf', 'kind': 'drive', 'goal': lambda: (dock_x + 1.5, float(self.last_dock[1]), YAW_W), 'timeout': 90, 'corridor_tray': True},
            {'name': 'bypass_lift', 'kind': 'drive', 'goal': lambda: (dock_x + 1.5, CORRIDOR_Y, YAW_W), 'timeout': 180, 'corridor_tray': True},
            {'name': 'cross_lift_corridor', 'kind': 'drive', 'goal': lambda: (DROP_X, CORRIDOR_Y, YAW_W), 'timeout': 240, 'corridor_tray': True},
            {'name': 'go_tray1', 'kind': 'drive', 'goal': lambda: (DROP_X, DROP_Y, YAW_W), 'timeout': 150, 'corridor_tray': True},
        ])
        self.arm_in_front = True

        for slot in slots:
            # Position robot base at this slot's Y while boxes rest safely in the pedestal tray.
            run_steps([
                {'name': 'go_slot_y', 'kind': 'drive', 'goal': lambda s=slot: (DELIVER_X, s.center_y_m, YAW_W), 'timeout': 60, 'safe_tray': True},
            ])
            scan = self.scan_tray()
            if not scan['complete']:
                raise WorkflowError('하역 전 트레이 스캔 불완전')
            matching = [b for b in scan['boxes'] if b['kind'] == slot.kind]
            if not matching:
                raise WorkflowError(f'하역할 {slot.kind} 박스를 트레이에서 찾지 못함')
            # Pick outermost (+Y) matching box first.
            target_box = max(matching, key=lambda b: float(b['y_m']))
            box_h = BOX[slot.kind][2]
            _, _, floor_local = mid_mount_pose()
            src_top = float(target_box.get('top_z_m', floor_local + box_h))

            def tray_pick_pos(h):
                return local_tray_point_to_world(target_box['x_m'], target_box['y_m'], src_top + h), R_DOWN

            def front_slot_pos(h):
                return np.array([slot.center_x_m, slot.center_y_m, TABLE_Z + box_h + h]), tcp_world()[1]

            lift_dz = 0.30  # low carry height: avoid fully-extended arm
            arc_z1 = TABLE_Z + 0.45 + box_h - 0.30
            arc_r1 = min(0.72, max(0.45, (DELIVER_X - ARM_OFF) - slot.center_x_m))
            run_steps([
                {'name': 'pre_pick_tray', 'kind': 'cart', 'target': lambda: tray_pick_pos(0.12), 'v': 0.10},
                {'name': 'approach_tray', 'kind': 'cart', 'target': lambda: tray_pick_pos(0.002), 'v': 0.04},
                {'name': 'suction_on2', 'kind': 'grip', 'close': True, 'timeout': 3.0},
                {'name': 'lock2', 'kind': 'call', 'fn': lock_gripped_box},
                {'name': 'lift2', 'kind': 'cart_rel', 'd': [0, 0, lift_dz], 'v': 0.08, 'check': check_hold},
                {'name': 'continuous_arc', 'kind': 'continuous_arc', 'radius1': arc_r1, 'z1': arc_z1, 'check': check_hold},
                {'name': 'front_hover', 'kind': 'cart', 'target': lambda: front_slot_pos(0.08), 'v': 0.08, 'check': check_hold},
                {'name': 'front_down', 'kind': 'cart', 'target': lambda: front_slot_pos(0.008), 'v': 0.03, 'contact_stop': True, 'check': check_hold},
                {'name': 'suction_off2', 'kind': 'grip', 'close': False, 'timeout': 2.0},
                {'name': 'unlock2', 'kind': 'call', 'fn': unlock_box},
                {'name': 'release_settle2', 'kind': 'wait', 'T': 1.0},
                {'name': 'front_retreat', 'kind': 'cart_rel', 'd': [0, 0, 0.25], 'v': 0.15},
            ])
            self.arm_in_front = True
            state['delivered_boxes'].append({
                'path': state['active_box_path'],
                'kind': slot.kind,
                'slot': [slot.center_x_m, slot.center_y_m],
            })

        self.trip_index += 1

    def return_to_shelf(self):
        dock_x = float(self.last_dock[0])
        steps = []
        if self.arm_in_front:
            steps.append({'name': 'arm_home_return', 'kind': 'joint', 'q': HOME, 'w': 0.8})
        steps.extend([
            {'name': 'leave_tray1', 'kind': 'drive', 'goal': lambda: (DROP_X, DROP_Y, YAW_W), 'timeout': 60},
            {'name': 'return_corridor_tray1', 'kind': 'drive', 'goal': lambda: (DROP_X, CORRIDOR_Y, YAW_W), 'timeout': 120},
            {'name': 'return_bypass_lift', 'kind': 'drive', 'goal': lambda: (dock_x + 1.5, CORRIDOR_Y, YAW_W), 'timeout': 180},
        ])
        run_steps(steps)
        self.arm_in_front = True


backend = IsaacBackend()
workflow_err = None
completed_batches = []
try:
    completed_batches = run_order(args.large, args.small, backend)
    # Pause briefly at the end for visual confirmation in GUI runs.
    run_steps([{'name': 'settle_end', 'kind': 'wait', 'T': 2.0}])
except Exception as exc:  # noqa: BLE001
    workflow_err = str(exc)
    log(f'WORKFLOW ERROR: {workflow_err}')

wall = time.time() - wall0

# ───────────────────────── 최종 판정 ─────────────────────────
used_paths = {b['path'] for kind in ('L', 'S') for b in shelf_catalog[kind] if b['used']}
delivered_results = []
all_delivered_ok = len(state['delivered_boxes']) == (args.large + args.small)
for entry in state['delivered_boxes']:
    p = entry['path']
    kind = entry['kind']
    h = BOX[kind][2]
    bp, bq = stock_prims[p].get_world_pose()
    bp = np.asarray(bp, float)
    bq = np.asarray(bq, float)
    inside = TRAY1[0] < bp[0] < TRAY1[1] and TRAY1[2] < bp[1] < TRAY1[3]
    on_table = abs(bp[2] - (TABLE_Z + h / 2)) < 0.025
    tilt = tilt_deg(bq)
    upright = tilt < 5.0
    if not (inside and on_table and upright):
        all_delivered_ok = False
    delivered_results.append({
        'box': p.rsplit('/', 1)[-1],
        'kind': kind,
        'pos': bp.round(4).tolist(),
        'slot_target': entry['slot'],
        'tilt_deg': round(tilt, 2),
        'on_worker_tray': bool(inside and on_table),
        'upright': bool(upright),
    })

disturbed = {}
for path, p0 in stock0.items():
    if path in used_paths:
        continue
    d = float(np.linalg.norm(world_pose(stage, path)[0] - p0))
    if d > 0.02:
        disturbed[path.rsplit('/', 1)[-1]] = round(d, 3)

final_tray_empty = state['last_scan'] is not None and state['last_scan']['complete'] and state['last_scan']['boxes'] == []
ok = bool(workflow_err is None and all_delivered_ok and final_tray_empty and completed_batches == planned_batches)

res = {
    'ok': ok,
    'requested': {'large': args.large, 'small': args.small},
    'planned_batches': planned_batches,
    'completed_batches': completed_batches,
    'delivered_boxes': delivered_results,
    'final_tray_empty': final_tray_empty,
    'max_slip_m': round(state['max_slip'], 4),
    'max_rel_deg': round(state['max_rel_deg'], 2),
    'status_not_closed_ticks': state['status_flicker'],
    'unused_stock_boxes_moved_over_2cm': disturbed,
    'sim_time_s': round(seq.t, 3),
    'wall_time_s': round(wall, 2),
    'world_steps': step_counter,
    'physics_dt': PHYS_DT,
    'render': not args.no_render,
    'headless': args.headless,
    'fail': workflow_err or seq.fail,
    'params': vars(args),
    'events': seq.events,
}
(OUT / 'result.json').write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str))
if trace_rows:
    with open(OUT / 'trace.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(trace_rows[0].keys()))
        w.writeheader()
        w.writerows(trace_rows)

log(f'RESULT ok={res["ok"]} batches={completed_batches} delivered={len(delivered_results)}/{args.large + args.small} '
    f'tray_empty={final_tray_empty} disturbed={disturbed} fail={res["fail"]} sim={seq.t:.1f}s wall={wall:.1f}s')
app.close()
