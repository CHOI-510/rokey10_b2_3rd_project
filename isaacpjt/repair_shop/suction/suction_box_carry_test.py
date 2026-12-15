"""흡착 로봇(robot3) 재고 박스 운반 시험: 선반 박스 -> 로봇 베이스 트레이 -> 작업자 트레이(Tray1)  (Isaac Sim 5.1).

main 의 정비소 환경(spawn_world + unified_env)을 그대로 연다. 대형 선반(/World/LargeWarehouse)에 놓인 StockBox_*_L / *_S
(동역학 박스, 전구 박스 아님)를 robot3(흡착 하드웨어)의 4컵 툴로 집는다. PR #52 의 툴 형상에는 흡착 물리가 없어서,
세션 레이어에서만 Isaac 공식 Surface Gripper(joint attach)를 컵 4개 위치에 붙인다. 원본 USD/코드는 수정하지 않는다.

순서: 선반 앞 정차 -> 윗면 흡착 -> 들기 -> 베이스 트레이에 내려놓기 -> 팔 접기 -> 주행(선반 앞 -> Tray1 앞) ->
      트레이에서 다시 흡착 -> 팔 호 이동 -> Tray1(상판 z=0.45) 위에 내려놓기
시험용 독립 스크립트이다(ROS · HMI · RMF 를 거치지 않는다). 모든 동작은 물리 콜백 안에서 진행한다.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOP = HERE.parent
sys.path.insert(0, str(SHOP))
sys.path.insert(0, str(SHOP / 'coop'))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--box', default='StockBox_1_1_1_L',
                help='/World/LargeWarehouse/<이름>. 윗면이 열린 위층(StockBox_*_1_*) 권장. L 예: StockBox_1_1_1_L · S 예: StockBox_1_1_4_S')
ap.add_argument('--carry', choices=['tray', 'hand'], default='tray',
                help='tray = 베이스 트레이에 싣고 주행(기본) · hand = 팔에 든 채 주행. 낮은 박스(S, 높이 0.15)는 팔 뒤쪽 낮은 트레이에 못 놓으므로 hand 사용')
ap.add_argument('--headless', action='store_true')
ap.add_argument('--no-render', action='store_true', help='world.step(render=False): 물리만 진행(결과는 렌더 켠 실행과 같음: 둘 다 1/240 s 제어 주기)')
ap.add_argument('--out', default='/tmp/suction_box_carry_run')
ap.add_argument('--coaxial-limit', type=float, default=900.0, help='Surface Gripper 축방향 힘 한계 N (시뮬 파라미터, 실제 흡착력 아님)')
ap.add_argument('--shear-limit', type=float, default=450.0, help='N')
ap.add_argument('--speed', type=float, default=2.0, help='팔 동작·주행 속도 배율 (1.0 = 보수적 기본, 접촉 직전 접근은 배율 미적용)')
ap.add_argument('--base-v', type=float, default=0.30)
ap.add_argument('--base-w', type=float, default=0.40)
ap.add_argument('--reach', type=float, default=0.72, help='팔 베이스에서 박스 중심까지 수평 거리 m')
ap.add_argument('--max-sim', type=float, default=400.0)
ap.add_argument('--gif-dir', default='', help='프레임 PNG 저장 폴더 (렌더 켠 실행에서만)')
ap.add_argument('--gif-dt', type=float, default=0.25, help='프레임 간격 (sim s)')
args, kit_args = ap.parse_known_args()
kit_args.append('--/app/useFabricSceneDelegate=false')      # run_sim.py 와 동일

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': args.headless, 'extra_args': kit_args})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension('isaacsim.robot.surface_gripper')
app.update()

import numpy as np  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from spawn import load_config, select_robots, spawn_world  # noqa: E402
from leader_follower_ctrl import RIDGEBACK_WHEEL_NAMES, MecanumFormationDriver  # noqa: E402

OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
ROBOT = '/World/robot3'
SHELF = '/World/LargeWarehouse'
BOX = f'{SHELF}/{args.box}'
SG = f'{ROBOT}/ur_tool0/SurfaceGripper'
CUP_XY = 0.045                    # PR #52 4컵 툴: 컵 중심 ±x, ±y (tool0 프레임)
TOOL_LEN = 0.137                  # tool0 -> 컵 끝면 (robot_hardware.install_suction_tool)
TABLE_Z = 0.45                    # 작업자 트레이(Tray1) 상판 (#76 에서 0.80 → 0.45 m)
TRAY1 = (0.9, 2.1, 5.2, 6.0)      # Tray1 x_min x_max y_min y_max
CORRIDOR_Y = 2.93                 # 선반 앞 -> Tray1 앞 주행 통로 (Station1 y>=3.6 · 로봇 폭 0.78 → 비어 있음)
DROP_X, DROP_Y = 2.9, 5.6         # Tray1 앞 정차 (서쪽을 봄)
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
select_robots(cfg, 'robot1,robot3')                      # robot3 = 흡착 하드웨어 (robot1 은 복제 원본이라 같이 연다)
world = spawn_world(cfg)
world.set_simulation_dt(physics_dt=1.0 / 240.0, rendering_dt=1.0 / 240.0)   # world.step 1회 = 물리 1스텝 -> 렌더 켬/끔 모두 제어 주기 240 Hz
import omni.usd  # noqa: E402

stage = omni.usd.get_context().get_stage()
assert stage.GetPrimAtPath(BOX).IsValid(), f'{BOX} 없음: 선반 박스 이름을 확인하세요 (--box)'
bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])


def bbox(path):
    b = bbc.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array(b.GetMin(), float), np.array(b.GetMax(), float)


b_min, b_max = bbox(BOX)
BOX_SIZE = b_max - b_min
BOX_H = float(BOX_SIZE[2])
box_c0 = (b_min + b_max) / 2
BOX_TOP0 = float(b_max[2])
_m = stage.GetPrimAtPath(BOX).GetAttribute('physics:mass')
BOX_MASS = float(_m.Get()) if _m and _m.HasValue() else float('nan')
log(f'박스 {args.box}: 중심 {box_c0.round(3).tolist()} 크기 {BOX_SIZE.round(3).tolist()} 질량 {BOX_MASS} kg')

stock0 = {}                                               # 선반의 다른 박스 시작 위치 (방해 여부 확인)
for p in stage.GetPrimAtPath(SHELF).GetChildren():
    if p.GetName().startswith('StockBox_'):
        stock0[p.GetPath().pathString] = world_pose(stage, p.GetPath().pathString)[0]

_cp, _cq = world_pose(stage, f'{ROBOT}/chassis_link')
_ap, _ = world_pose(stage, f'{ROBOT}/ur_base_link')
ARM_OFF = float((qmat(_cq).T @ (_ap - _cp))[0])           # 차체 중심 -> 팔 베이스 (차체 전방)
DOCK = np.array([box_c0[0] + ARM_OFF + args.reach, box_c0[1]])    # 서쪽(-x)을 보고 정차: 팔 베이스 0.25 + 도달 0.72 앞에 박스 중심
START = DOCK + np.array([0.7, 0.0])
YAW_W = math.pi                                           # 서쪽
log(f'팔 오프셋 {ARM_OFF:.3f} m · 선반 앞 정차 {DOCK.round(3).tolist()} (서쪽을 봄)')

# 로봇 베이스 트레이 위치 (차체 좌표). 일체형 페데스탈이면 홈 바닥, 아니면 cfg 의 베이스 트레이 상판
_rcfg = next(r for r in cfg['robots'] if r['name'] == 'robot3')
_tray_prim = f'{ROBOT}/mid_mount/arm_pedestal/floor_boxes'
if not stage.GetPrimAtPath(_tray_prim).IsValid():
    _tray_prim = _rcfg.get('base_tray_prim') or f'{ROBOT}/chassis_link/place_tray/plate'
assert stage.GetPrimAtPath(_tray_prim).IsValid(), f'베이스 트레이 prim 을 찾지 못함: {_tray_prim}'
_tmn, _tmx = bbox(_tray_prim)
TRAY_REL = qmat(_cq).T @ (np.array([(_tmn[0] + _tmx[0]) / 2, (_tmn[1] + _tmx[1]) / 2, _tmx[2]]) - _cp)
log(f'베이스 트레이({_tray_prim.split("/World/robot3/")[-1]}) 윗면 중심(차체 좌표) {TRAY_REL.round(3).tolist()}')

with Usd.EditContext(stage, stage.GetSessionLayer()):
    # (1) 로봇을 선반 앞 시작 위치로 (Play 전 배치) · robot3 ROS 그래프(바퀴 명령) 끔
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

    # (2) Surface Gripper + 컵 4개 부착점 (D6, 컵 끝면, 전진축 Z). 툴 형상(SuctionTool)은 unified_env 가 이미 장착함
    assert stage.GetPrimAtPath(f'{ROBOT}/ur_tool0/SuctionTool').IsValid(), 'robot3 에 흡착 툴이 없음 (robots[].hardware: suction 확인)'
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
            jp.GetAttribute(f'limit:{ax}:physics:high').Set(-1.0)       # 잠금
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
        # body1 = wrist_3 (같은 점을 가리키도록 프레임 일치). 없으면 world 고정 joint 가 되어 Closing 에서 멈춘다. 흡착 시 플러그인이 대상 박스로 교체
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
box_rb = SingleRigidPrim(BOX)
box_rb.initialize()
PHYS_DT = world.get_physics_dt()
log(f'DOF {len(dof)} · 팔 {arm_idx.tolist()} · 바퀴 {wheel_idx.tolist()} · physics_dt {PHYS_DT:.5f}')


def q_arm():
    return art.get_dof_positions(dof_indices=arm_idx).numpy()[0].astype(float)


def body_pose(path):
    return world_pose(stage, path)


def box_pose():
    p, q = box_rb.get_world_pose()
    return np.asarray(p, float), np.asarray(q, float)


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
SLOW_STEPS = {'approach', 'approach_tray', 'tray_down', 'front_down', 'tray_hover', 'front_hover'}   # 접촉 직전 접근·내려놓기는 배율 미적용
SLOW_JOINT = {'pre_pick_high', 'to_tray_high'}                                                    # 팔을 앞뒤로 크게 돌리는 관절 이동도 미적용


# ───────────────────────── 시퀀서 (물리 콜백) ─────────────────────────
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

    def add(self, name, kind, **kw):
        self.steps.append(dict(name=name, kind=kind, **kw))

    def ev(self, msg, **kw):
        e = {'t': round(self.t, 3), 'step': self.steps[self.i]['name'] if 0 <= self.i < len(self.steps) else '-', 'msg': msg, **kw}
        self.events.append(e)
        log(f't={self.t:7.2f} [{e["step"]}] {msg} {kw if kw else ""}')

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
            kk = 1.0 if s['name'] in SLOW_STEPS else args.speed
            T = max(0.6 / kk, 1.875 * dist / (s.get('v', 0.15) * kk))
            self.st.update(p0=p0, R0=R0, p1=p1, R1=R1, T=T, q=self.q_cmd.copy())
        elif k == 'joint':
            q1 = s['q']() if callable(s['q']) else np.asarray(s['q'], float)
            if q1 is None:
                self.fail = f'{s["name"]}: IK 해 없음'
                return
            kk = 1.0 if s['name'] in SLOW_JOINT else args.speed
            T = max(1.0 / kk, 1.875 * float(np.max(np.abs(q1 - self.q_cmd))) / (s.get('w', 0.6) * kk))
            self.st.update(q0=self.q_cmd.copy(), q1=q1, T=T)
        elif k == 'drive':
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
        st['q'] = np.asarray(sol, float)
        self.q_cmd = st['q']
        return self.t - st['t0'] >= st['T'] + s.get('settle', 0.3)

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
                self.ev('흡착 완료', status=status, objs=gv.get_gripped_objects()[0])
            elif not s['close'] and status in ('0', 'Open') and el > 0.3:
                fin = True
                self.ev('해제 완료', status=status)
            elif el > s.get('timeout', 3.0):
                self.fail = f'{s["name"]}: 그리퍼 상태 {status}'
        elif k == 'wait':
            fin = self.t - self.st['t0'] >= s['T']
        elif k == 'drive':
            bp = body_pose(f'{ROBOT}/chassis_link')
            r_ = max(0.05, min(1.0, (self.t - self.st['t0']) / (2.5 / args.speed)))       # 박스가 트레이에서 밀리지 않도록 가속 램프
            self.st['drv'].v_max = args.base_v * args.speed * r_
            self.st['drv'].w_max = args.base_w * args.speed * r_
            w, arrived, pe, ye = self.st['drv'].compute(bp[0][:2], yaw_of(bp[1]))
            self.wheel = w
            if arrived:
                self.st.setdefault('arr', self.t)
            fin = arrived and self.t - self.st['arr'] > 0.4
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
                if e > 0.04:
                    self.fail = f'{s["name"]}: TCP 미도달 {e * 100:.1f} cm'
                    self.ev('실패', reason=self.fail)
                    return
            else:
                self.ev('완료')
            self.st = None


seq = Seq()
state = {'grip_rel': None}


def lock_rel():
    bp, bq = box_pose()
    tp, tR = tcp_world()
    state['grip_rel'] = (tR.T @ (bp - tp), qmat(bq).T @ tR)


def check_hold():
    """흡착 중 박스-TCP 상대 위치가 5 cm 이상 변하면 미끄러짐/낙하."""
    if state['grip_rel'] is None:
        return None
    bp, bq = box_pose()
    tp, tR = tcp_world()
    d = float(np.linalg.norm(tR.T @ (bp - tp) - state['grip_rel'][0]))
    Rrel = qmat(bq).T @ tR
    ang = math.degrees(math.acos(np.clip((np.trace(Rrel @ state['grip_rel'][1].T) - 1) / 2, -1, 1)))
    state['max_slip'] = max(state.get('max_slip', 0.0), d)
    state['max_rel_deg'] = max(state.get('max_rel_deg', 0.0), ang)
    if str(gv.get_surface_gripper_status()[0]) not in ('2', 'Closed'):
        state['status_flicker'] = state.get('status_flicker', 0) + 1
    if d > 0.05:
        return f'박스 상대 이동 {d * 100:.1f} cm (낙하/이탈)'
    return None


# 툴 x = 월드 y, 툴 y = 월드 x (박스 yaw 만큼 회전) -> 판이 박스 윗면 안에 들어간다
R_DOWN = np.column_stack([[0, 1.0, 0], [1.0, 0, 0], [0, 0, -1.0]])
AIM = box_c0[:2]
R_AIM = R_DOWN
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


def pre_q_top():
    return ik_at([AIM[0], AIM[1], BOX_TOP0 + 0.10], R_AIM, FRONT_SEEDS)


def tray_top_world():
    cp, cq = body_pose(f'{ROBOT}/chassis_link')
    return cp + qmat(cq) @ TRAY_REL


def tray_pos(h):
    p = tray_top_world()
    return np.array([p[0], p[1], p[2] + BOX_H + h]), tcp_world()[1]


def box_top_pos(h):
    bp, _ = box_pose()
    return np.array([bp[0], bp[1], bp[2] + BOX_H / 2 + h])


def R_box():
    return ROT(yaw_of(box_pose()[1])) @ R_DOWN


def front_pos(h):
    cp, cq = body_pose(f'{ROBOT}/chassis_link')
    fwd = np.array([math.cos(yaw_of(cq)), math.sin(yaw_of(cq))])
    xy = cp[:2] + fwd * (ARM_OFF + args.reach)
    return np.array([xy[0], xy[1], TABLE_Z + BOX_H + h]), tcp_world()[1]


def log_tray():
    cp, cq = body_pose(f'{ROBOT}/chassis_link')
    bp, bq = box_pose()
    first = state.get('tray_rel') is None
    state['tray_rel'] = qmat(cq).T @ (bp - cp)
    if first:
        seq.ev('박스 트레이 안착 확인', rel_to_chassis=state['tray_rel'].round(3).tolist(), tilt_deg=round(tilt_deg(bq), 2))
    return None


def check_in_tray():
    if state.get('tray_rel') is None:
        return None
    cp, cq = body_pose(f'{ROBOT}/chassis_link')
    bp, _ = box_pose()
    d = float(np.linalg.norm(qmat(cq).T @ (bp - cp) - state['tray_rel']))
    state['tray_move'] = max(state.get('tray_move', 0.0), d)
    return f'트레이 안에서 박스 이동 {d * 100:.1f} cm (트레이 이탈 의심)' if d > 0.40 else None


ARC_Z = TABLE_Z + 0.50            # 호 이동 높이(박스 윗면 TCP). 베이스 트레이 위로 박스 바닥이 충분히 떠 있도록
seq.add('home', 'joint', q=HOME, w=0.8)
seq.add('dock', 'drive', goal=lambda: (DOCK[0], DOCK[1], YAW_W), timeout=60)
seq.add('pre_top', 'joint', q=pre_q_top, w=0.8)
seq.add('approach', 'cart', target=lambda: (np.array([AIM[0], AIM[1], BOX_TOP0 + 0.002]), R_AIM), v=0.04)
seq.add('suction_on', 'grip', close=True, timeout=3.0)
seq.add('lock', 'wait', T=0.2)
# 위층 이웃 박스 윗면(z=0.98)과 간격 0.15 m 이므로, 선반에서 살짝 들어 올린 뒤 팔 쪽으로 당겨 오고 이웃 위로 충분히 올린 다음 회전한다
seq.add('lift', 'cart_rel', d=[0, 0, 0.15], v=0.08, check=check_hold)
seq.add('pull_in', 'cart_rel', d=[0.27, 0, 0.30], v=0.08, check=check_hold)
if args.carry == 'tray':
    seq.add('to_tray_high', 'joint', q=lambda: ik_at(*tray_pos(0.30), REAR_SEEDS), w=0.5, check=check_hold)
    seq.add('tray_hover', 'cart', target=lambda: tray_pos(0.08), v=0.08, check=check_hold)
    seq.add('tray_down', 'cart', target=lambda: tray_pos(0.008), v=0.04, check=check_hold)
    seq.add('suction_off', 'grip', close=False, timeout=2.0)
    seq.add('release_settle', 'wait', T=1.0)
    seq.add('tray_check', 'wait', T=0.2, check=log_tray)
    seq.add('retreat_up', 'cart_rel', d=[0, 0, 0.25], v=0.15)
    seq.add('arm_home', 'joint', q=HOME, w=0.8)
    seq.add('go_corridor', 'drive', goal=lambda: (DOCK[0], CORRIDOR_Y, YAW_W), check=check_in_tray)
    seq.add('go_east', 'drive', goal=lambda: (DROP_X, CORRIDOR_Y, YAW_W), check=check_in_tray, timeout=180)
    seq.add('go_tray1', 'drive', goal=lambda: (DROP_X, DROP_Y, YAW_W), check=check_in_tray)
    seq.add('go_close', 'drive', goal=lambda: (DROP_X - 0.2, DROP_Y, YAW_W), check=check_in_tray)
else:
    seq.add('back_off', 'drive', goal=lambda: (DOCK[0] + 0.7, DOCK[1], YAW_W), check=check_hold)      # 선반 기둥(높이 1.2 m)을 피해 먼저 뒤로 빠진다
    seq.add('go_corridor', 'drive', goal=lambda: (DOCK[0] + 0.7, CORRIDOR_Y, YAW_W), check=check_hold)
    seq.add('go_east', 'drive', goal=lambda: (DROP_X, CORRIDOR_Y, YAW_W), check=check_hold, timeout=180)
    seq.add('go_tray1', 'drive', goal=lambda: (DROP_X, DROP_Y, YAW_W), check=check_hold)
    seq.add('go_close', 'drive', goal=lambda: (DROP_X - 0.2, DROP_Y, YAW_W), check=check_hold)
if args.carry == 'tray':
    seq.add('pre_pick_high', 'joint', q=lambda: ik_at(box_top_pos(0.40), R_box(), REAR_SEEDS), w=0.7)
    seq.add('pre_pick_tray', 'cart', target=lambda: (box_top_pos(0.10), R_box()), v=0.10)
    seq.add('approach_tray', 'cart', target=lambda: (box_top_pos(0.002), R_box()), v=0.04)
    seq.add('suction_on2', 'grip', close=True, timeout=3.0)
    seq.add('lock2', 'wait', T=0.2)
    seq.add('lift2', 'cart_rel', d=[0, 0, 0.68], v=0.08, check=check_hold)
# 베이스 트레이(차체 뒤) -> Tray1(차체 앞): 팔 베이스 축 주위 호, 고도 유지, 툴 수직
for _k, (_th, _r) in enumerate(() if args.carry == 'hand' else ((150, 0.50), (120, 0.55), (90, 0.60), (60, 0.65), (30, 0.70), (0, args.reach))):
    def _arc(th=_th, r=_r):
        ab = seq.arm_base()[0]
        cp, cq = body_pose(f'{ROBOT}/chassis_link')
        a_ = yaw_of(cq) + math.radians(th)
        return np.array([ab[0] + r * math.cos(a_), ab[1] + r * math.sin(a_), ARC_Z + BOX_H - 0.30]), tcp_world()[1]
    seq.add(f'arc{_k}', 'cart', target=_arc, v=0.15, check=check_hold)
seq.add('front_hover', 'cart', target=lambda: front_pos(0.08), v=0.08, check=check_hold)
seq.add('front_down', 'cart', target=lambda: front_pos(0.008), v=0.04, check=check_hold)
seq.add('suction_off2', 'grip', close=False, timeout=2.0)
seq.add('release_settle2', 'wait', T=1.0)
seq.add('settle_end', 'wait', T=1.5)

orig_tick = seq.tick
WATCH = [pth for pth, p0 in stock0.items() if pth != BOX and np.linalg.norm(p0[:2] - box_c0[:2]) < 0.8]


def tick(dt):
    orig_tick(dt)
    if 0 <= seq.i < len(seq.steps):
        nm = seq.steps[seq.i]['name']
        if nm.startswith('lock') and state['grip_rel'] is None:
            lock_rel()
        if nm.startswith('suction_off'):
            state['grip_rel'] = None
    if seq.t - seq.last_log >= 1.0 / 30.0 - 1e-9:                       # 30 Hz 기록 (sim time)
        seq.last_log = seq.t
        for pth in WATCH:                                               # 이웃 박스가 처음 5 mm 넘게 움직인 순간 기록
            if pth not in state.setdefault('watch_hit', {}) and np.linalg.norm(world_pose(stage, pth)[0] - stock0[pth]) > 0.005:
                state['watch_hit'][pth] = seq.steps[seq.i]['name'] if 0 <= seq.i < len(seq.steps) else 'end'
                seq.ev('이웃 박스 이동 감지', box=pth.rsplit('/', 1)[-1])
        bp, bq = box_pose()
        cp, cq = body_pose(f'{ROBOT}/chassis_link')
        tp, _ = tcp_world()
        seq.rows.append({
            't': round(seq.t, 4), 'step': seq.steps[seq.i]['name'] if 0 <= seq.i < len(seq.steps) else 'end',
            'box_x': bp[0], 'box_y': bp[1], 'box_z': bp[2], 'box_tilt_deg': tilt_deg(bq), 'box_yaw_deg': math.degrees(yaw_of(bq)),
            'base_x': cp[0], 'base_y': cp[1], 'base_yaw_deg': math.degrees(yaw_of(cq)),
            'tcp_x': tp[0], 'tcp_y': tp[1], 'tcp_z': tp[2], 'grip_status': str(gv.get_surface_gripper_status()[0])})


def on_physics(step):
    try:
        tick(float(step))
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
    bp, _ = box_pose()
    cp, _ = body_pose(f'{ROBOT}/chassis_link')
    target = (bp + cp) / 2 + np.array([0, 0, 0.3])
    eye = target + np.array([2.6, -3.0, 2.0])
    _gif_eye[0] = eye if _gif_eye[0] is None else 0.85 * _gif_eye[0] + 0.15 * eye
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        xf = UsdGeom.Xformable(stage.GetPrimAtPath('/World/ShotCam'))
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(look_at(_gif_eye[0], target))
    for _ in range(3):
        app.update()
    capture_viewport_to_file(vp, str(Path(args.gif_dir) / f'f{idx:04d}.png'))
    for _ in range(3):
        app.update()


world.play()
wall0 = time.time()
n = 0
while app.is_running() and not seq.done and not seq.fail and seq.t < args.max_sim:
    world.step(render=not args.no_render)
    n += 1
    if shot_ok and seq.t - state.get('gif_t', -1e9) >= args.gif_dt:
        state['gif_t'] = seq.t
        state['gif_n'] = state.get('gif_n', 0) + 1
        take_gif_frame(state['gif_n'])
wall = time.time() - wall0

# ───────────────────────── 판정 ─────────────────────────
bp, bq = box_pose()
inside = TRAY1[0] < bp[0] < TRAY1[1] and TRAY1[2] < bp[1] < TRAY1[3]
on_table = abs(bp[2] - (TABLE_Z + BOX_H / 2)) < 0.02
upright = tilt_deg(bq) < 5.0
disturbed = {}
for path, p0 in stock0.items():
    if path == BOX:
        continue
    d = float(np.linalg.norm(world_pose(stage, path)[0] - p0))
    if d > 0.02:
        disturbed[path.rsplit('/', 1)[-1]] = round(d, 3)
res = {
    'ok': bool(seq.done and inside and on_table and upright),
    'box': args.box, 'box_size_m': BOX_SIZE.round(3).tolist(), 'box_mass_kg': BOX_MASS,
    'on_worker_tray': bool(inside and on_table), 'upright': bool(upright),
    'box_final': {'pos': bp.round(4).tolist(), 'tilt_deg': round(tilt_deg(bq), 2), 'yaw_deg': round(math.degrees(yaw_of(bq)), 2)},
    'box_start': box_c0.round(4).tolist(),
    'max_slip_m': round(state.get('max_slip', 0.0), 4), 'max_rel_deg': round(state.get('max_rel_deg', 0.0), 2),
    'status_not_closed_ticks': state.get('status_flicker', 0), 'base_tray_move_m': round(state.get('tray_move', 0.0), 3),
    'other_stock_boxes_moved_over_2cm': disturbed, 'neighbor_first_moved_at_step': {k.rsplit('/', 1)[-1]: v for k, v in state.get('watch_hit', {}).items()},
    'sim_time_s': round(seq.t, 3), 'wall_time_s': round(wall, 2), 'world_steps': n, 'physics_dt': PHYS_DT,
    'render': not args.no_render, 'headless': args.headless, 'done': seq.done, 'fail': seq.fail,
    'params': vars(args), 'events': seq.events,
}
(OUT / 'result.json').write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str))
if seq.rows:
    with open(OUT / 'trace.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(seq.rows[0].keys()))
        w.writeheader()
        w.writerows(seq.rows)
log(f'RESULT ok={res["ok"]} fail={seq.fail} box={res["box_final"]} on_worker_tray={res["on_worker_tray"]} '
    f'disturbed={disturbed} sim={seq.t:.1f}s wall={wall:.1f}s')
app.close()
