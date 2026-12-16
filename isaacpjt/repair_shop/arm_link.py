"""Isaac 쪽 팔 명령 수신 · 실행 (PC A · isaac_python 전용)

표준 메시지(std_msgs/String)만 쓴다. repair_interfaces import 금지.
반드시 enable_extension('isaacsim.ros2.bridge') + simulation_app.update() 이후에 import 한다.

약속 (docs/INTERFACES.md)
  구독 /<ns>/arm_cmd    : "<id> pick <item>"  |  "<id> place <preset>"  |  "<id> stop" (그 명령 중단)
  발행 /<ns>/arm_result : "<id> ok"           |  "<id> fail <이유>"

구성
  ArmLink : ROS 토픽 받기 · 결과 보내기
  ArmTask : pick / place 단계 진행 (좌표는 매번 장면 prim 에서 읽음 · 숫자 좌표 없음)
  ArmMotion (arm_motion.py) : 실제 팔 · 그리퍼 움직임 ← 상엽이 채우는 곳

grasp_mode (sim_config.yaml)
  attach  : 그리퍼를 닫는 순간 공구 물리를 끄고(kinematic) 그리퍼 끝을 따라오게 함 → 놓을 때 해제 (0.5차)
  physics : 실제 마찰 파지. 들고 나서 물체가 올라왔는지로 성공 판정 (나중 · 지환)
"""
import math
import os
import time

import numpy as np

from shop_config import asset_path

try:                         # ROS 없이 arm_motion 만 쓰는 standalone(grasp_standalone.py)에서는 없어도 된다
    import rclpy
    from std_msgs.msg import String
except ImportError:
    rclpy = String = None

ARM_CMD = 'arm_cmd'          # repair_common/names.py 와 같은 값 (Isaac 은 import 못 해서 복사)
ARM_RESULT = 'arm_result'


# ── ROS ──────────────────────────────────────────────────────────
class ArmLink:
    def __init__(self, ns: str):
        if rclpy is None:
            raise ImportError('rclpy 가 없습니다 (isaacsim.ros2.bridge 확장을 먼저 켜세요)')
        if not rclpy.ok():
            rclpy.init()
        self.ns = ns
        self.node = rclpy.create_node(f'isaac_arm_link_{ns}')
        self.pub = self.node.create_publisher(String, f'/{ns}/{ARM_RESULT}', 10)
        self.node.create_subscription(String, f'/{ns}/{ARM_CMD}', self._on_cmd, 10)
        self._queue = []
        self._seen = set()           # 같은 id 두 번 실행 방지
        self._stops = set()          # 중단 요청된 id
        print(f'[arm_link] /{ns}/{ARM_CMD} 대기')

    def _on_cmd(self, msg: String):
        parts = msg.data.strip().split()
        if len(parts) == 2 and parts[1] == 'stop':
            self._stops.add(parts[0])
            print(f'[arm_link] ← {parts[0]} stop')
            return
        if len(parts) >= 2 and parts[1] == 'pick_cv':
            # main observed_pick: "<id> pick_cv <item> <sec> <nsec> x y z qx qy qz qw" (base_link, 검증 끝난 관측)
            # → #43 실행부의 CV 파지점(cv_pose)으로 넘긴다
            if len(parts) != 12:
                print(f'[arm_link] pick_cv 형식 오류 무시: "{msg.data}"')
                return
            try:
                x, y, z, qx, qy, qz, qw = (float(v) for v in parts[5:12])
            except ValueError:
                print(f'[arm_link] pick_cv 숫자 오류 무시: "{msg.data}"')
                return
            yaw = float(np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
            parts = [parts[0], 'pick', parts[2], repr(x), repr(y), repr(z), repr(yaw)]
        if len(parts) < 3 or parts[1] not in ('pick', 'place'):
            print(f'[arm_link] 형식 오류 무시: "{msg.data}"')
            return
        cid, op, arg = parts[0], parts[1], parts[2]
        cv_pose = None
        if op == 'pick' and len(parts) >= 6:
            try:
                cx, cy, cz = float(parts[3]), float(parts[4]), float(parts[5])
                cyaw = float(parts[6]) if len(parts) >= 7 else None
                cv_pose = (cx, cy, cz, cyaw)
            except ValueError:
                cv_pose = None
        if cid in self._seen:
            return
        self._seen.add(cid)
        self._queue.append((cid, op, arg, cv_pose))
        if cv_pose is not None:
            print(f'[arm_link] ← {cid} {op} {arg} (CV base_xyz=({cv_pose[0]:.3f},{cv_pose[1]:.3f},{cv_pose[2]:.3f}))')
        else:
            print(f'[arm_link] ← {cid} {op} {arg}')

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def stop_requested(self, cid: str) -> bool:
        return cid in self._stops

    def take(self):
        return self._queue.pop(0) if self._queue else None

    def reply(self, cid: str, ok: bool, reason: str = ''):
        text = f'{cid} ok' if ok else f'{cid} fail {reason or "unknown"}'
        self.pub.publish(String(data=text))
        print(f'[arm_link] → {text}', flush=True)

    def close(self):
        self.node.destroy_node()


# ── 동작 뒤 접기 · 응답 (run_sim.RobotArm) ─────────────────────────
def home_result(pending, r):
    """접기 결과 r ('done' · 'fail' · 'running'=시간 초과)을 반영한 응답. 못 접었으면 성공으로 알리지 않는다."""
    if pending is None or r == 'done':
        return pending
    cid, _, reason = pending
    return cid, False, 'stop_home_failed' if reason == 'stopped' else 'home_failed'


class HomeTimer:
    """접기 · ArmTask 단계 시간 제한. sim 초(접기 20 s) 또는 wall 90 s 중 먼저 (GPU 가 느려도 동작이 잘리지 않고, sim 이 멈춰도 끝난다)."""

    SIM_TIMEOUT = 20.0
    WALL_TIMEOUT = 90.0                   # pick_place_server 의 stop_timeout(95 s) 보다 짧게 유지

    def __init__(self, sim_now, wall_now, sim_timeout=SIM_TIMEOUT):
        self.sim0, self.wall0 = sim_now, wall_now
        self.sim_timeout = sim_timeout

    def remaining(self, sim_now, wall_now):
        self.sim0 = min(self.sim0, sim_now)          # Stop → Play 로 sim 시간이 되감기면 다시 셈
        return min(self.sim_timeout - (sim_now - self.sim0),
                   self.WALL_TIMEOUT - (wall_now - self.wall0))


# ── 장면 prim 위치 읽기 · 쓰기 ─────────────────────────────────────
# 시뮬레이션 중에는 물리 결과가 USD 에 바로 안 써질 수 있어서(Fabric) Isaac core API 를 먼저 쓴다.
_XFORM = None
_cache = {}
_rb_cache = {}


def resolve_rigid_body_path(path: str) -> str:
    """물체 루트 Xform 아래 실제 동적 RigidBodyAPI 자식이 있으면 그 경로를 반환한다 (Front_Bumper/drill/socket_wrench 호환)."""
    if not path:
        return path
    if path in _rb_cache:
        return _rb_cache[path]
    from pxr import Usd, UsdPhysics
    root = _stage().GetPrimAtPath(path)
    if root and root.IsValid():
        if root.HasAPI(UsdPhysics.RigidBodyAPI):
            _rb_cache[path] = path
            return path
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                _rb_cache[path] = str(p.GetPath())
                return _rb_cache[path]
    return path


def _xform_cls():
    global _XFORM
    if _XFORM is None:
        try:
            from isaacsim.core.prims import SingleXFormPrim as cls       # Isaac 4.5 ~ 5.x
        except ImportError:
            try:
                from omni.isaac.core.prims import XFormPrim as cls       # 예전 버전
            except ImportError:
                cls = False
        _XFORM = cls
    return _XFORM


def _stage():
    import omni.usd
    return omni.usd.get_context().get_stage()


def _valid(path):
    return _stage().GetPrimAtPath(path).IsValid()


def _wrap(path):
    if path not in _cache:
        _cache[path] = _xform_cls()(path)
    return _cache[path]


def world_pose(path):
    """prim 의 월드 위치 (x, y, z) 와 쿼터니언 (w, x, y, z). 없으면 None."""
    if not _valid(path):
        return None
    if _xform_cls():
        p, q = _wrap(path).get_world_pose()
        return np.array(p, dtype=float), np.array(q, dtype=float)
    from pxr import Usd, UsdGeom
    m = UsdGeom.Xformable(_stage().GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t, q = m.ExtractTranslation(), m.ExtractRotationQuat()
    im = q.GetImaginary()
    return np.array([t[0], t[1], t[2]]), np.array([q.GetReal(), im[0], im[1], im[2]])


def set_world_pose(path, pos, quat):
    if _xform_cls():
        _wrap(path).set_world_pose(position=np.asarray(pos, dtype=float),
                                   orientation=np.asarray(quat, dtype=float))
        return
    from pxr import Gf, UsdGeom
    xf = UsdGeom.Xformable(_stage().GetPrimAtPath(path))
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Quatd(float(quat[0]), Gf.Vec3d(*map(float, quat[1:]))))


def top_z(path):
    """prim 경계상자 윗면 z (트레이 · 책상 표면 높이). 모양 없는 빈 Xform(표시용)이면 None."""
    from pxr import Usd, UsdGeom
    prim = _stage().GetPrimAtPath(path)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return None if rng.IsEmpty() else rng.GetMax()[2]


def yaw_quat(q):
    """쿼터니언에서 z축 회전(yaw)만 남긴 쿼터니언 (w, x, y, z)."""
    w, x, y, z = q
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array([np.cos(yaw / 2.0), 0.0, 0.0, np.sin(yaw / 2.0)])


def set_kinematic(path, on: bool):
    from pxr import UsdPhysics
    prim = _stage().GetPrimAtPath(path)
    api = UsdPhysics.RigidBodyAPI(prim) if prim.HasAPI(UsdPhysics.RigidBodyAPI) \
        else UsdPhysics.RigidBodyAPI.Apply(prim)
    api.CreateKinematicEnabledAttr().Set(bool(on))


def spawn_item(path, usd='', size=0.05):
    """장면에 물체가 없으면 만든다. usd 파일이 있으면 그걸, 없으면 작은 상자(대역)."""
    import os
    from pxr import Gf, UsdGeom, UsdPhysics
    stage = _stage()
    if usd and not os.path.isabs(usd):            # 상대경로 = sim_config.yaml 폴더 기준
        usd = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), usd))
    if usd and os.path.exists(usd):
        prim = stage.DefinePrim(path, 'Xform')
        prim.GetReferences().AddReference(usd)
    else:
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(size)
        cube.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.5, 0.1)])
        prim = cube.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    _cache.pop(path, None)
    print(f'[arm_link] 물체 생성: {path} ({"usd" if usd and os.path.exists(usd) else "상자 대역"})')


# ── 쿼터니언 (w, x, y, z) ─────────────────────────────────────────
def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def q_inv(q):
    q = np.asarray(q, dtype=float)
    return np.array([q[0], -q[1], -q[2], -q[3]]) / float(np.dot(q, q))


def q_rot(q, v):
    return q_mul(q_mul(q, np.array([0.0, *v])), q_inv(q))[1:]


# ── pick / place 단계 ─────────────────────────────────────────────
def robot_base_path(rcfg):
    """주행하면 실제로 움직이는 몸체 prim. /World/robotN 루트는 스폰 자리에 남아 있어서 쓰면 안 됨."""
    if rcfg.get('base_prim'):
        return rcfg['base_prim']
    from pxr import Usd
    root = _stage().GetPrimAtPath(rcfg.get('prim', ''))
    if root and root.IsValid():
        for prim in Usd.PrimRange(root):
            if prim.GetName() in ('base_link', 'chassis_link'):
                rcfg['base_prim'] = str(prim.GetPath())
                print(f"[arm_link] {rcfg.get('name')} 몸체 기준 prim: {rcfg['base_prim']}", flush=True)
                return rcfg['base_prim']
    print(f"[arm_link] !! base_link 못 찾음 → 루트 사용: {rcfg.get('prim')}", flush=True)
    rcfg['base_prim'] = rcfg.get('prim', '')
    return rcfg['base_prim']


TOOLBOX_ITEMS = ('toolbox_A', 'toolbox_B')
TOOLBOX_BODY_DEPTH = 0.05  # Top face to the closed pad center, meters.

TOOL_TABLE_Z = 0.80   # 공구 정리대(/World/ToolTable) 상판 · 작업자 작업대(Tray1/2)는 place_targets.tray z − 0.02 (0.45 m)


# 0.80m 공구함 상판 모서리 회피용 고공 경유 자세 및 후방 베이스 트레이 선회 경유 자세 (task-876 실물리 검증 통과 값)
_TABLE_CLEAR_Q = np.deg2rad([18.0, -100.0, 75.0, 115.0, 90.0, -24.0])
_BASE_TRAY_VIA_Q = np.deg2rad([160.0, -95.0, 105.0, 80.0, 90.0, 0.0])
# 작업자 트레이 스캔: 접은 스캔 홈 → 카메라가 트레이 중심을 사선(기본 45°)으로 내려다보는 TCP 자세 (PR #111 의 --return-to-shelf 방식)
_TRAY_SCAN_HOME_Q = np.deg2rad([0, -95, 130, 55, 90, 0])
# 작업자 트레이 위에 있을 수 있는 가장 높은 물품 = 흡착 박스 L (assets.yaml stock_box_l z 0.30 m). 스캔 높이 추정 대신 이 값 기준으로 위를 지나간다
_TRAY_MAX_OBSTACLE_H = 0.30
_TRAY_SCAN_DIST_H = 0.80          # 트레이 중심에서 로봇 쪽으로 물러난 카메라 수평 거리 (m) · 0.55 는 로봇 쪽 가까운 칸이 사각이라 0.80
_SIDE_FRONT_VIA_Q = np.deg2rad([20.0, -100.0, 50.0, -40.0, -90.0, 0.0])
_SIDE_REAR_VIA_Q = np.deg2rad([115.0, -95.0, 90.0, -85.0, -90.0, 0.0])

_LOCAL_MESH_PTS_CACHE = {}


def _live_mesh_points_world(prim_path: str):
    """동적 RigidBody의 실시간 PhysX 포즈(world_pose)를 반영한 월드 메쉬 정점 배열(Nx3)을 반환한다.

    주의: 시뮬레이션 재생 중 UsdGeom.XformCache는 초기 스폰 USD 변환만 반환하므로,
    초기 1회만 RigidBody 로컬 좌표계 정점을 캐싱한 뒤 매 호출 시 실시간 world_pose(rb_path)로 변환한다.
    """
    if not prim_path:
        return None
    rb_path = resolve_rigid_body_path(prim_path)
    rb_pose = world_pose(rb_path)
    if rb_pose is None:
        return None
    if prim_path not in _LOCAL_MESH_PTS_CACHE:
        from pxr import Usd, UsdGeom
        st = _stage()
        root = st.GetPrimAtPath(prim_path)
        if not root or not root.IsValid():
            return None
        xc = UsdGeom.XformCache(Usd.TimeCode.Default())
        pts_w0 = []
        for pr in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
            if pr.IsA(UsdGeom.Mesh):
                raw = UsdGeom.Mesh(pr).GetPointsAttr().Get()
                if raw:
                    arr = np.asarray(raw, dtype=float)
                    M = xc.GetLocalToWorldTransform(pr)
                    R_m = np.array([[M[i][j] for j in range(3)] for i in range(3)], dtype=float)
                    t_m = np.array([M[3][0], M[3][1], M[3][2]], dtype=float)
                    pts_w0.append(arr @ R_m + t_m)
            elif pr.IsA(UsdGeom.Cube):
                hs = 0.5 * float(UsdGeom.Cube(pr).GetSizeAttr().Get() or 1.0)
                arr = np.array(
                    [[sx, sy, sz] for sx in (-hs, hs) for sy in (-hs, hs) for sz in (-hs, hs)],
                    dtype=float,
                )
                M = xc.GetLocalToWorldTransform(pr)
                R_m = np.array([[M[i][j] for j in range(3)] for i in range(3)], dtype=float)
                t_m = np.array([M[3][0], M[3][1], M[3][2]], dtype=float)
                pts_w0.append(arr @ R_m + t_m)
        if pts_w0:
            all_w0 = np.vstack(pts_w0)
            rb_prim = st.GetPrimAtPath(rb_path)
            M_rb = xc.GetLocalToWorldTransform(rb_prim) if (rb_prim and rb_prim.IsValid()) else None
            if M_rb is not None:
                R_rows = np.array([[M_rb[i][j] for j in range(3)] for i in range(3)], dtype=float)
                for r_i in range(3):
                    rn = float(np.linalg.norm(R_rows[r_i]))
                    if rn > 1e-12:
                        R_rows[r_i] /= rn
                R_col0 = R_rows.T
                t_rb0 = np.array([M_rb[3][0], M_rb[3][1], M_rb[3][2]], dtype=float)
            else:
                R_col0 = _quat_to_rotm(rb_pose[1])
                t_rb0 = np.asarray(rb_pose[0], dtype=float)
            _LOCAL_MESH_PTS_CACHE[prim_path] = (R_col0.T @ (all_w0 - t_rb0).T).T
        else:
            _LOCAL_MESH_PTS_CACHE[prim_path] = np.zeros((0, 3), dtype=float)

    pts_local = _LOCAL_MESH_PTS_CACHE[prim_path]
    if len(pts_local) == 0:
        return None
    R_w = _quat_to_rotm(rb_pose[1])
    return (R_w @ pts_local.T).T + np.asarray(rb_pose[0], dtype=float)


def _mesh_center_and_z_bounds_world(prim_path: str):
    """실시간 PhysX 포즈 기준 실제 메쉬 정점들의 중앙값과 바닥/상단 Z(z_min, z_max)를 반환한다."""
    all_pts = _live_mesh_points_world(prim_path)
    if all_pts is None:
        rb = resolve_rigid_body_path(prim_path)
        p = world_pose(rb)
        if p is None:
            return None
        return np.asarray(p[0], dtype=float), float(p[0][2]) - 0.015, float(p[0][2]) + 0.015
    lo = np.percentile(all_pts, 2.0, axis=0)
    hi = np.percentile(all_pts, 98.0, axis=0)
    med = np.median(all_pts, axis=0)
    return med, float(lo[2]), float(hi[2])


def _live_world_aabb(prim_path: str):
    """실시간 PhysX 포즈 기준 메쉬 정점 AABB (lo, hi). 정점을 못 읽으면 USD 경계상자, 둘 다 없으면 None."""
    pts = _live_mesh_points_world(prim_path)
    if pts is not None and len(pts):
        return np.percentile(pts, 1.0, axis=0), np.percentile(pts, 99.0, axis=0)
    from pxr import Usd, UsdGeom
    prim = _stage().GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None
    rng = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(prim).ComputeAlignedRange()
    if rng.IsEmpty():
        return None
    return np.array(rng.GetMin(), dtype=float), np.array(rng.GetMax(), dtype=float)


def _quat_to_rotm(q):
    w, x, y, z = (float(v) for v in q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def _rotm_to_quat(R):
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = 0.5 / np.sqrt(tr + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    return q / np.linalg.norm(q)


def _extract_side_neck_world(prim_path: str):
    """선 자세 전동드릴(drill.usda) 실시간 PhysX 월드 정점에서 임의 위치·360° 회전에 대응해
    상단 몸체 주축(barrel_u_2d)과 잘록한 손잡이 목 3D 중심(neck) 및 바닥 높이(z_min)를 추출한다."""
    all_pts = _live_mesh_points_world(prim_path)
    if all_pts is None or len(all_pts) < 20:
        p = world_pose(resolve_rigid_body_path(prim_path))
        if p is None:
            return None, None, None
        tz_bot = float(p[0][2]) - 0.11
        return np.array([float(p[0][0]), float(p[0][1]), tz_bot + 0.082]), tz_bot, np.array([1.0, 0.0], dtype=float)

    z_min = float(np.percentile(all_pts[:, 2], 1.0))
    z_max = float(np.percentile(all_pts[:, 2], 99.5))
    H = max(0.08, z_max - z_min)
    c_xy = all_pts[:, :2].mean(axis=0)

    # 상단 모터 배럴 구간(상위 45%)에서 2D PCA로 드릴 전후 배럴 주축(barrel_u_2d) 추출
    top_sel = all_pts[:, 2] >= (z_min + 0.55 * H)
    pca_xy = all_pts[top_sel, :2] if int(top_sel.sum()) >= 20 else all_pts[:, :2]
    pca_c = pca_xy - pca_xy.mean(axis=0)
    ew, ev = np.linalg.eigh(np.cov(pca_c.T))
    u_2d = ev[:, int(np.argmax(ew))].astype(float)
    u_2d /= max(1e-9, float(np.linalg.norm(u_2d)))

    # PR #35 perceive_side 동일 원리: 5mm 높이 슬라이스별 배럴축 폭을 재서 위·아래보다 좁은 손잡이 목 구간 탐색
    s_proj = (all_pts[:, :2] - c_xy) @ u_2d
    v_2d = np.array([-u_2d[1], u_2d[0]], dtype=float)
    v_proj = (all_pts[:, :2] - c_xy) @ v_2d
    z_rel = all_pts[:, 2] - z_min
    dz = 0.005
    prof = []
    for z0 in np.arange(0.0, H, dz):
        sl = (z_rel >= z0) & (z_rel < z0 + dz)
        if int(sl.sum()) < 10:
            continue
        lo, hi = np.percentile(s_proj[sl], [3.0, 97.0])
        v_med = float(np.median(v_proj[sl]))
        prof.append((z0 + 0.5 * dz, float(lo), float(hi), float(hi - lo), v_med))

    if len(prof) >= 6:
        parr = np.asarray(prof, dtype=float)
        zc, ext = parr[:, 0], parr[:, 3]
        neck_idx = []
        for k in range(len(parr)):
            below = ext[zc < zc[k] - 0.01]
            above = ext[zc > zc[k] + 0.01]
            if len(below) and len(above) and below.max() > ext[k] + 0.015 and above.max() > ext[k] + 0.015:
                neck_idx.append(k)
        if neck_idx:
            runs, cur = [], [neck_idx[0]]
            for k in neck_idx[1:]:
                if zc[k] - zc[cur[-1]] <= 1.6 * dz:
                    cur.append(k)
                else:
                    runs.append(cur)
                    cur = [k]
            runs.append(cur)
            best_run = max(runs, key=len)
            z_h = float(np.mean(zc[best_run]))
            s_h = float(np.median(0.5 * (parr[best_run, 1] + parr[best_run, 2])))
            v_h = float(np.median(parr[best_run, 4]))
            neck_xy = c_xy + s_h * u_2d + v_h * v_2d
            return np.array([float(neck_xy[0]), float(neck_xy[1]), z_min + z_h], dtype=float), z_min, u_2d

    sel = (all_pts[:, 2] >= z_min + 0.065) & (all_pts[:, 2] <= z_min + 0.098)
    band = all_pts[sel] if int(sel.sum()) >= 6 else all_pts
    neck = 0.5 * (np.percentile(band, 10.0, axis=0) + np.percentile(band, 90.0, axis=0))
    neck[2] = z_min + 0.082
    return neck, z_min, u_2d


class ArmTask:
    """매 프레임 step() 호출. done 이 True 가 되면 ok / reason 을 읽는다.

    held: 로봇별로 run_sim.py 가 유지하는 dict. pick 으로 잡은 물체를 place 때까지 기억한다.
    """

    def __init__(self, cid, op, arg, motion, robot_cfg, cfg, held, cv_pose=None, base_drive=None):
        self.cid, self.op, self.arg = cid, op, arg
        self.m, self.rcfg, self.cfg = motion, robot_cfg, cfg
        self.held = held
        self.cv_pose = cv_pose
        self.arm = cfg['arm']
        # 베이스 전진/후진: Nav2 없이 메카넘 바퀴 속도를 직접 준다(cmd_vel 과 같은 단순 주행). 훅으로 덮어쓸 수 있다 · arm.tray_base_drive: false 면 끔
        self.base_drive = base_drive or (self._wheel_drive if cfg['arm'].get('tray_base_drive', True) else None)
        self._wheel_state = None
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.quat = np.array(self.arm['grasp_quat'], dtype=float)
        base = world_pose(robot_base_path(robot_cfg))      # grasp_quat · offset 은 '로봇이 보는 방향' 기준
        self.base_p = base[0] if base is not None else np.zeros(3)
        self.base_yaw = yaw_quat(base[1]) if base is not None else np.array([1.0, 0, 0, 0])
        self.quat = q_mul(self.base_yaw, self.quat)
        self.done, self.ok, self.reason = False, False, ''
        self._grab_pos = None
        self._place_pos = None
        self._place_surface_z = None
        self._released_item = None
        self._base_tray_pos = None
        self.pick_to_base_tray = bool(cfg.get('pick_to_base_tray', not self.attach))
        self.steps = self._plan()
        self.i = 0
        self.timer = None

    # 단계 목록 = (이름, 함수) · 함수는 'running' | 'done' | 'fail'
    def _plan(self):
        plan = self._plan_base()
        # 작업자 트레이(tray)에 내려놓을 때: 로봇 트레이에서 집기 전에(팔이 빈 상태) 트레이를 한 번 스캔해 빈 자리를 정한다
        if (self.op != 'pick' and self.arg == 'tray' and self.held.get('item') and self.held.get('in_base_tray')
                and self.arm.get('tray_scan', True)):
            plan = [
                ('open_pre_scan', lambda: self.m.gripper(False)),
                ('tray_scan_clear', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                ('tray_scan_home', lambda: self.m.goto_joints(_TRAY_SCAN_HOME_Q)),
                ('tray_scan_pose', self._goto_tray_scan_pose),
                ('tray_scan', self._scan_worker_tray),
                ('tray_scan_return', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
            ] + plan
            # 스캔으로 정한 자리로 갈 때는 장애물 위로 올라간 채 이동하고 수직으로 내린다 (옆으로 밀어 넘어뜨리지 않게)
            clear = lambda: self._goto_place(getattr(self, '_scan_clear_dz', self.arm['approach_height']))   # noqa: E731
            out = []
            for name, fn in plan:
                if name == 'above':
                    out.append(('above_clear', clear))
                out.append((name, fn))
                if name == 'tray_pick_clear':        # 팔이 로봇 위에 모인 채 물품을 쥔 상태 → 팔이 안 닿는 자리면 여기서 앞으로 이동
                    out.append(('approach_drive', lambda: self._drive_to(getattr(self, '_scan_approach_m', 0.0))))
                if name == 'up':
                    out.append(('up_clear', clear))
                    out.append(('retreat_drive', lambda: self._drive_to(0.0)))   # 팔을 올린 채 원위치로 후진 → 이후 팔 회전·홈 복귀
            plan = out
        return plan

    def _plan_base(self):
        if self.op == 'pick':
            item = self.cfg['items'].get(self.arg)
            if item is None:
                return self._fail_plan('unknown_item')
            if item.get('blocked_reason'):
                return self._fail_plan(f"blocked:{item['blocked_reason']}")
            if self.held.get('item'):
                return self._fail_plan('already_holding')
            # main #41: 로봇별 공구 인스턴스(prim_by_robot)가 있으면 그 로봇 것을 집는다
            item_prim = (item.get('prim_by_robot') or {}).get(self.rcfg.get('name'), item['prim'])
            self.item_path = item_prim
            self.item_usd = str(asset_path(item['asset'])) if 'asset' in item else item.get('usd', '')
            pick_prim = (item.get('pick_prim_by_robot') or {}).get(self.rcfg.get('name'))
            self.pick_path = pick_prim or item.get('pick_prim') or ('' if 'pick_offset' in item else item_prim)
            self.pick_offset = item.get('pick_offset')               # 로봇 기준 [앞, 왼쪽, 높이]
            self.teleport = bool(item.get('teleport', False))
            self.approach = str(item.get('approach', 'top'))
            self.grasp_z_offset = float(item.get('grasp_z_offset', 0.0))
            self.grasp_local_xy = item.get('grasp_local_xy')
            if self.arg in TOOLBOX_ITEMS and (
                    self.attach or self.teleport or not self.pick_to_base_tray
                    or not self.rcfg.get('base_tray_prim')):
                return self._fail_plan('toolbox_physical_tray_required')
            if self.arg in TOOLBOX_ITEMS and self._cv_pose_world() is None:
                return self._fail_plan('toolbox_cv_pose_required')

            if not self.attach and self.approach == 'side':
                plan = [
                    ('open_pre', lambda: self.m.gripper(False)),
                    ('side_clear', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
                    ('side_pre_high', lambda: self._goto_side_item(-0.15, 0.10)),
                    ('side_pre', lambda: self._goto_side_item(-0.15, 0.0)),
                    ('side_in', lambda: self._goto_side_item(0.0, 0.0)),
                    ('close', lambda: self.m.gripper(True)),
                    ('grab', self._grab_side),
                    ('lift', lambda: self._goto_side_item(0.0, 0.16)),
                    ('check', self._check_grasp),
                ]
                if self.pick_to_base_tray and self.rcfg.get('base_tray_prim'):
                    plan.extend([
                        ('side_lift_clear', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
                        ('side_tray_via', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
                        ('side_tray_above', lambda: self._goto_side_base_tray(0.0, 0.15)),
                        ('side_tray_down', lambda: self._goto_side_base_tray(0.0, 0.015)),
                        ('side_tray_open', lambda: self.m.gripper(False)),
                        ('side_tray_back', lambda: self._goto_side_base_tray(-0.13, 0.015)),
                        ('side_tray_up', lambda: self._goto_side_base_tray(-0.13, 0.16)),
                        ('side_return_via', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
                        ('mark_base_tray', self._mark_in_base_tray),
                    ])
                return plan

            plan = [
                ('open_pre', lambda: self.m.gripper(False)),
                ('table_clear', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                ('above', lambda: self._goto_item(self.arm['approach_height'])),
                ('down', lambda: self._goto_item(0.0)),
                ('close', lambda: self.m.gripper(True)),
                ('grab', self._grab),
                ('lift', lambda: self._goto_item(self.arm['lift_height'])),
                ('check', self._check_grasp),
            ]
            # PR #35 검증 구간: 책상(0.80m ToolTable)에서 물리 파지 후 고공 선회를 거쳐 로봇 베이스 상판 트레이에 안착
            if not self.attach and self.pick_to_base_tray and self.rcfg.get('base_tray_prim'):
                plan.extend([
                    ('lift_clear', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                    ('tray_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
                    # 공구를 쥔 채 손목 회전은 트레이 위 고공(상판 +0.55m)에서 끝내고, 이후엔 자세 고정 수직 하강만 한다.
                    ('base_tray_high', lambda: self._goto_base_tray(0.55)),
                    ('base_tray_above', lambda: self._goto_base_tray(0.14)),
                    ('base_tray_down', lambda: self._goto_base_tray(self._tray_release_height())),
                    ('base_tray_open', lambda: self.m.gripper(False)),
                    ('base_tray_up', lambda: self._goto_base_tray(0.15)),
                    ('tray_return_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
                    ('mark_base_tray', self._mark_in_base_tray),
                ])
            return plan

        target = self.cfg['place_targets'].get(self.arg)
        if target is None:
            return self._fail_plan('unknown_preset')
        if not self.held.get('item'):
            return self._fail_plan('not_holding')
        self.target = target

        # PR #40 검증 구간: 로봇 베이스 트레이 -> 작업자 초록 작업대(0.45 m) 또는 공구 테이블(0.80 m) 역방향 물리 파지·안착
        if self.held.get('in_base_tray'):
            if self.held.get('approach') == 'side':
                return [
                    ('open_pre', lambda: self.m.gripper(False)),
                    ('tray_side_via', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
                    ('tray_side_pre_high', lambda: self._goto_side_tray_item(-0.13, 0.13)),
                    ('tray_side_pre', lambda: self._goto_side_tray_item(-0.13, 0.0)),
                    ('tray_side_in', lambda: self._goto_side_tray_item(0.0, 0.0)),
                    ('tray_side_close', lambda: self.m.gripper(True)),
                    ('tray_side_grab', self._grab_from_tray),
                    ('tray_side_lift', lambda: self._goto_side_tray_item(0.0, 0.20)),
                    ('tray_side_clear', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
                    ('table_side_fwd', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
                    ('place_side_above', lambda: self._goto_side_place(0.0, 0.14)),
                    ('place_side_down', lambda: self._goto_side_place(0.0, 0.015)),
                    ('open', lambda: self.m.gripper(False)),
                    ('release', self._release),
                    ('place_side_back', lambda: self._goto_side_place(-0.14, 0.015)),
                    ('place_side_up', lambda: self._goto_side_place(-0.14, 0.15)),
                    ('verify_place', self._verify_place),
                    ('table_side_end', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
                    ('home', self.m.home),
                ]
            return [
                ('open_pre', lambda: self.m.gripper(False)),
                ('tray_pick_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
                ('tray_pick_above', lambda: self._goto_base_tray_item(0.14)),
                ('tray_pick_down', lambda: self._goto_base_tray_item(0.0)),
                ('tray_pick_close', lambda: self.m.gripper(True)),
                ('tray_pick_grab', self._grab_from_tray),
                ('tray_pick_lift', lambda: self._goto_base_tray_item(0.18)),
                ('tray_pick_check', self._check_toolbox_regrasp),
                ('tray_pick_clear', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
                ('table_clear_fwd', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                ('above', lambda: self._goto_place(self.arm['approach_height'])),
                ('down', lambda: self._goto_place(0.0)),
                ('open', lambda: self.m.gripper(False)),
                ('release', self._release),
                ('up', lambda: self._goto_place(self.arm['approach_height'])),
                ('verify_place', self._verify_place),
                ('table_clear_end', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                ('home', self.m.home),
            ]

        return [('above', lambda: self._goto_place(self.arm['approach_height'])),
                ('down', lambda: self._goto_place(0.0)),
                ('open', lambda: self.m.gripper(False)),
                ('release', self._release),
                ('up', lambda: self._goto_place(self.arm['approach_height'])),
                ('verify_place', self._verify_place),
                ('home', self.m.home)]

    _TRAY_NAMES = ('Tray1', 'Tray2')

    def _worker_tray_surface(self):
        """기본 놓을 곳(place_targets.tray)이 속한 작업자 트레이의 (bounds, 윗면 z). 못 찾으면 None."""
        nominal = self._rel(self.target['offset'])
        for name in self._TRAY_NAMES:
            box = _live_world_aabb(f'/World/{name}/Top')
            if box is None:
                continue
            lo, hi = box
            if lo[0] - 0.05 <= nominal[0] <= hi[0] + 0.05 and lo[1] - 0.05 <= nominal[1] <= hi[1] + 0.05:
                return (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])), float(hi[2])
        return None

    def _goto_tray_scan_pose(self):
        """카메라가 트레이 중심을 사선으로 내려다보는 TCP 자세로 이동 (도달 불가면 각도를 바꿔 시도). 목표는 처음 한 번만 계산한다."""
        goal = getattr(self, '_tray_scan_goal', None)
        if goal is None:
            surf = self._worker_tray_surface()
            if surf is None:
                self.reason = 'worker_tray_not_found'
                return 'fail'
            (x0, x1, y0, y1), z = surf
            cam_path = f'{self.rcfg["prim"]}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
            cp, cq = world_pose(cam_path)
            tp, tq = world_pose(self.rcfg['tcp_prim'])
            tool_r = _quat_to_rotm(tq)
            rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
            rel_r = tool_r.T @ _quat_to_rotm(cq)
            center = np.array([(x0 + x1) / 2, (y0 + y1) / 2, z + 0.10])
            back = np.append(np.asarray(self.base_p[:2], float) - center[:2], 0.0)
            back /= max(1e-9, float(np.linalg.norm(back)))
            base_tilt = float(self.arm.get('tray_scan_tilt_deg', 45.0))
            dist_h = float(self.arm.get('tray_scan_dist_h', _TRAY_SCAN_DIST_H))
            for tilt in (base_tilt, base_tilt + 10, base_tilt - 10, base_tilt + 20):
                t = math.radians(tilt)
                cam_pos = center + back * dist_h + np.array([0.0, 0.0, dist_h * math.tan(t)])
                zc = (cam_pos - center) / np.linalg.norm(cam_pos - center)
                xc = np.cross([0.0, 0.0, 1.0], zc)
                xc /= np.linalg.norm(xc)
                yc = np.cross(zc, xc)
                tool = np.column_stack((xc, yc, zc)) @ rel_r.T
                pos = cam_pos - tool @ rel_p
                quat = _rotm_to_quat(tool)
                if self.m.can_reach(pos, quat):
                    goal = (pos, quat)
                    print(f'[arm_link] [{self.rcfg.get("name")}] 트레이 스캔 자세: 시선 {tilt:.0f}° 사선 · 카메라 {np.round(cam_pos, 3).tolist()}', flush=True)
                    break
            if goal is None:
                self.reason = 'tray_scan_pose_unreachable'
                return 'fail'
            self._tray_scan_goal = goal
        return self.m.goto(*goal)

    def _max_advance(self, bounds):
        """차체 앞면 ~ 트레이 가까운 가장자리 사이 거리에서 여유(arm.tray_base_clearance, 기본 0.10 m)를 뺀 전진 한도. 상한 arm.tray_base_advance_max."""
        box = _live_world_aabb(f'{robot_base_path(self.rcfg)}')
        if box is None:
            return 0.0
        fwd = q_rot(self.base_yaw, np.array([1.0, 0.0, 0.0]))[:2]
        fwd = fwd / max(1e-9, float(np.linalg.norm(fwd)))
        corners = lambda lo, hi: [(x, y) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]    # noqa: E731
        front = max(float(np.dot(c, fwd)) for c in corners(box[0][:2], box[1][:2]))
        x0, x1, y0, y1 = bounds
        near = min(float(np.dot(c, fwd)) for c in [(x0, y0), (x0, y1), (x1, y0), (x1, y1)])
        gap = near - front
        return float(max(0.0, min(float(self.arm.get('tray_base_advance_max', 0.5)), gap - float(self.arm.get('tray_base_clearance', 0.10)))))

    def _wheel_drive(self, forward_m):
        """작업 시작 위치 기준 forward_m 만큼 앞으로 (0 = 원위치). 메카넘 4륜 속도 목표를 직접 준다(cmd_vel 과 같은 단순 주행 · 방향은 시작 방향 유지)."""
        from coop.leader_follower_ctrl import RIDGEBACK_WHEEL_NAMES, MecanumFormationDriver
        st = self._wheel_state
        if st is None:
            dofs = list(self.m.robot.dof_names)
            yaw0 = float(2.0 * math.atan2(self.base_yaw[3], self.base_yaw[0]))
            st = self._wheel_state = {'idx': np.array([dofs.index(w) for w in RIDGEBACK_WHEEL_NAMES], dtype=np.int32),
                                      'yaw0': yaw0, 'fwd': np.array([math.cos(yaw0), math.sin(yaw0)]), 'goal': None}
        if st['goal'] != round(float(forward_m), 4):
            st['goal'] = round(float(forward_m), 4)
            st['driver'] = MecanumFormationDriver(self.base_p[:2] + st['fwd'] * float(forward_m), st['yaw0'],
                                                  v_max=0.15, w_max=0.3, pos_tol_m=0.02)
            print(f'[arm_link] [{self.rcfg.get("name")}] 베이스 이동: 시작 위치 기준 전진 {forward_m:.2f} m (바퀴 속도 직접 구동)', flush=True)
        bp = world_pose(robot_base_path(self.rcfg))
        cur_yaw = float(math.atan2(2.0 * (bp[1][0] * bp[1][3] + bp[1][1] * bp[1][2]), 1.0 - 2.0 * (bp[1][2] ** 2 + bp[1][3] ** 2)))
        wheels, arrived, _pe, _ye = st['driver'].compute(bp[0][:2], cur_yaw)
        self.m.robot.set_dof_velocity_targets(np.asarray(wheels, float).reshape(1, 4), dof_indices=st['idx'])
        return 'done' if arrived else 'running'

    def stop_base(self):
        """베이스 바퀴 정지 · 스캔 렌더 프로덕트 정리. 도착 · 실패 · 시간 초과 · 관제 취소(run_sim 이 호출) 어느 경우에도 쓴다."""
        st = self._wheel_state
        if st is not None and st.get('goal') is not None:
            self.m.robot.set_dof_velocity_targets(np.zeros((1, 4)), dof_indices=st['idx'])
            st['goal'] = None
        scanner = getattr(self, '_tray_scanner', None)
        if scanner is not None:
            scanner.close()
            self._tray_scanner = None

    def _drive_to(self, forward_m):
        """베이스를 작업 시작 위치 기준 forward_m 만큼 앞으로 (0 이면 원위치). 필요 없으면 즉시 done."""
        if float(getattr(self, '_scan_approach_m', 0.0)) <= 1e-3:
            return 'done'
        if self.base_drive is None:
            self.reason = 'worker_tray_needs_approach'
            return 'fail'
        return self.base_drive(float(forward_m))

    def _scan_worker_tray(self):
        """깊이 스캔 → 점유 격자 → 들고 있는 물품 발자국이 들어가는 가장 가까운 빈 자리 → self._scan_slot."""
        import worker_tray_layout as wtl
        from worker_tray_scan import TrayScanner
        if getattr(self, '_tray_scanner', None) is None:
            surf = self._worker_tray_surface()
            if surf is None:
                self.reason = 'worker_tray_not_found'
                return 'fail'
            self._tray_surface = surf
            cam_prim = f'{self.rcfg["prim"]}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
            self._tray_scanner = TrayScanner(cam_prim, world_pose)
        scanner = self._tray_scanner
        shot = scanner.poll()
        if scanner.error:
            self.reason = scanner.error
            return 'fail'
        if shot is None:
            return 'running'
        bounds, surface_z = self._tray_surface
        occupied, seen = wtl.occupancy_from_depth(
            shot['depth'], shot['camera_position'], shot['camera_rotation'], shot['fx'], shot['fy'],
            surface_z_m=surface_z, bounds=bounds)
        dbg = os.environ.get('TRAY_SCAN_DEBUG_DIR')
        if dbg:                                    # 시험용: 스캔 입력과 점유 격자를 저장해 눈으로 확인한다
            np.savez(os.path.join(dbg, 'tray_scan.npz'), depth=shot['depth'], cam_pos=shot['camera_position'],
                     cam_rot=shot['camera_rotation'], fx=shot['fx'], occupied=occupied, seen=seen,
                     bounds=np.array(bounds), surface_z=surface_z)
        box = _live_world_aabb(self.held['item'])
        if box is None:
            self.reason = 'held_item_size_unknown'
            return 'fail'
        footprint = (float(box[1][0] - box[0][0]), float(box[1][1] - box[0][1]))
        nominal = self._rel(self.target['offset'])
        reach = float(self.arm.get('tray_reach_m', 1.15))
        max_adv = self._max_advance(bounds) if self.base_drive is not None else 0.0   # 차체 앞면이 트레이 가장자리에 닿지 않는 전진 한도
        base_xy = (float(self.base_p[0]), float(self.base_p[1]))

        def plan(radius):
            return wtl.plan_slot(occupied, seen, footprint, bounds=bounds, reference_xy=(float(nominal[0]), float(nominal[1])),
                                 allow_rotate=False, reach_xy=base_xy, reach_radius_m=radius)
        slot = plan(reach)
        approach = 0.0
        if slot is None and max_adv > 0:                      # 제자리에서는 안 닿음 → 들고 앞으로 이동해서 놓는다
            slot = plan(reach + max_adv)
            if slot is not None:
                fwd_v = q_rot(self.base_yaw, np.array([1.0, 0.0, 0.0]))[:2]
                fwd_v = fwd_v / max(1e-9, float(np.linalg.norm(fwd_v)))
                rel = np.array([slot.x_m - base_xy[0], slot.y_m - base_xy[1]])
                lat = float(rel[0] * -fwd_v[1] + rel[1] * fwd_v[0])
                approach = float(rel @ fwd_v) - math.sqrt(max(reach ** 2 - lat ** 2, 0.0)) + 0.03
                if approach > max_adv:
                    slot, approach = None, 0.0
                approach = max(0.0, approach)
        self._scan_approach_m = approach
        print(f'[arm_link] [{self.rcfg.get("name")}] 작업자 트레이 스캔: 점유 {int(occupied.sum())}칸 · 미관측 {int((~seen).sum())}칸 '
              f'· 물품 {footprint[0]:.2f}x{footprint[1]:.2f} m → 자리 {slot} · 전진 {approach:.2f} m', flush=True)
        self._tray_scanner = None
        if slot is None:
            self.reason = 'worker_tray_no_free_space'
            return 'fail'
        self._scan_slot = slot
        # 들고 가는 물품 바닥이 트레이 위에 있을 수 있는 가장 높은 물품(_TRAY_MAX_OBSTACLE_H)보다 높게 이동한 뒤 수직으로 내린다
        obstacle_h = float(self.arm.get('tray_obstacle_max_h', _TRAY_MAX_OBSTACLE_H))
        self._scan_clear_dz = max(float(self.arm['approach_height']), obstacle_h + 0.06)
        print(f'[arm_link] [{self.rcfg.get("name")}] 접근 높이 +{self._scan_clear_dz:.2f} m (트레이 위 최고 물품 높이 {obstacle_h:.2f} m 기준)', flush=True)
        return 'done'

    def _apply_scan_slot(self, pos):
        """스캔으로 정한 자리가 있으면 놓을 xy 를 그 자리로 바꾼다 (높이는 그대로)."""
        slot = getattr(self, '_scan_slot', None)
        if slot is not None:
            pos[0], pos[1] = slot.x_m, slot.y_m
        return pos

    def _rel(self, offset):
        """로봇 기준 [앞, 왼쪽, 높이(바닥 기준)] → 월드 좌표."""
        f, l, z = (float(v) for v in offset)
        p = self.base_p + q_rot(self.base_yaw, np.array([f, l, 0.0]))
        p[2] = z
        return p

    def _fail_plan(self, reason):
        def f():
            self.reason = reason
            return 'fail'
        return [(reason, f)]

    def step(self, sim_now):
        if self.done:
            return
        if self.timer is None:               # 단계의 첫 프레임부터 셈
            self.timer = HomeTimer(sim_now, time.monotonic(), self.arm['step_timeout'])
        name, fn = self.steps[self.i]
        if self.attach and self.held.get('item'):
            self._follow()                   # 붙어 있는 동안 매 프레임 그리퍼 끝을 따라감
        elif not self.attach and getattr(self.m, '_gripping', False) and self.held.get('item') and not self.held.get('in_base_tray'):
            if name not in ('open_pre', 'close', 'open', 'base_tray_open', 'side_tray_open', 'tray_pick_close', 'tray_side_close'):
                self.m.gripper(True)         # 운반 선회 구간 내내 예압 목표 유지 (열기 직후에는 _gripping=False 로 자동 해제)
            self._slip_reflex()              # PR #35/PR #40 운반 중 미세 미끄러짐(2.5mm) 감지 시 즉시 예압 보강
        r = fn()
        if r == 'done':
            self.i += 1
            self.timer = None
            if self.i >= len(self.steps):
                self.done, self.ok = True, True
        elif r == 'fail':
            self.done, self.ok = True, False
            self.reason = self.reason or name
        elif self.timer.remaining(sim_now, time.monotonic()) <= 0:
            self.done, self.ok = True, False
            self.reason = f'timeout_{name}'
        if name in ('approach_drive', 'retreat_drive') and (r != 'running' or self.done):
            self.stop_base()                 # 도착 · 실패 · 시간 초과 어느 쪽이든 바퀴를 멈춘다

    def _compute_generalized_top_grasp(self, prim_path: str, ref_quat: np.ndarray, min_surf_z: float = None):
        """PR #35/PR #40 일반화 상단 파지 계획기: 물체 위치·회전(0~360°)이 바뀌어도 실시간 3D 점군 PCA 주축과
        무게중심 부근 최소 폭(손잡이 잘록한 허리) 슬라이스를 탐색해 손가락 닫힘축을 수직 정렬한다."""
        pts = _live_mesh_points_world(prim_path)
        if pts is None or len(pts) < 12:
            return None

        z_lo = float(np.percentile(pts[:, 2], 2.0))
        z_hi = float(np.percentile(pts[:, 2], 98.0))
        xy = pts[:, :2]
        com_xy = np.median(xy, axis=0)
        xy_c = xy - xy.mean(axis=0)
        cov = np.cov(xy_c.T)
        eigvals, eigvecs = np.linalg.eigh(cov)
        u_2d = eigvecs[:, int(np.argmax(eigvals))]
        u_2d /= max(1e-9, float(np.linalg.norm(u_2d)))
        v_2d = np.array([-u_2d[1], u_2d[0]], dtype=float)

        u_proj = (xy - com_xy) @ u_2d
        v_proj = (xy - com_xy) @ v_2d
        hgt = np.clip(pts[:, 2] - z_lo, 0.002, None)
        u_com = float(np.sum(u_proj * hgt) / max(1e-9, float(np.sum(hgt))))
        u_min, u_max = float(np.percentile(u_proj, 3.0)), float(np.percentile(u_proj, 97.0))
        span_u = max(0.02, u_max - u_min)
        half_band = max(0.012, 0.08 * span_u)

        best_xy = com_xy.copy()
        best_sel = np.ones(len(pts), dtype=bool)
        best_cost = 1e9
        for u_c in np.linspace(-0.22 * span_u, 0.22 * span_u, 11):
            sel = np.abs(u_proj - u_c) <= half_band
            if int(sel.sum()) < 6:
                continue
            vs = v_proj[sel]
            v_lo, v_hi = float(np.percentile(vs, 3.0)), float(np.percentile(vs, 97.0))
            width = v_hi - v_lo
            if width < 0.004 or width > 0.098:
                continue
            v_mid = 0.5 * (v_lo + v_hi)
            # 폭이 좁은 손잡이 구간 + 부피 질량중심(u_com) 근접 동시 최적화 (스패너 헤드·소켓 헤드·끝단 자동 회피)
            cost = 0.70 * width + 0.65 * abs(u_c - u_com)
            if cost < best_cost:
                best_cost = cost
                best_xy = com_xy + u_c * u_2d + v_mid * v_2d
                best_sel = sel

        surf_z = float(min_surf_z) if min_surf_z is not None else z_lo
        z_sl_lo = float(np.percentile(pts[best_sel, 2], 5.0))
        z_sl_hi = float(np.percentile(pts[best_sel, 2], 95.0))
        z_sl_mid = 0.5 * (z_sl_lo + z_sl_hi)
        tcp_z = min(surf_z + 0.042, max(surf_z + 0.034, z_sl_mid + 0.024))
        grasp_pos = np.array([float(best_xy[0]), float(best_xy[1]), float(tcp_z)], dtype=float)

        # PR #35 closing_axis_world 동일 기준: 검증된 하향 기준 자세(ref_quat)의 닫힘축을 측정하고,
        # 물체 주축(u_2d)에 수직인 ±v_2d 방향으로 최소 Z회전(dpsi ∈ [-90°, +90°])만 더해 임의 360° 물체 회전에 대응한다.
        import math
        rprim = self.rcfg['prim']
        p_tcp, q_tcp = world_pose(self.rcfg['tcp_prim'])
        p_lpad, _ = world_pose(f'{rprim}/gripper_left_inner_finger_pad')
        p_rpad, _ = world_pose(f'{rprim}/gripper_right_inner_finger_pad')
        if any(x is None for x in (p_tcp, p_lpad, p_rpad)):
            return grasp_pos, ref_quat

        R_tcp = _quat_to_rotm(q_tcp)
        close_loc = R_tcp.T @ (p_rpad - p_lpad)
        close_loc /= max(1e-9, float(np.linalg.norm(close_loc)))
        close_ref_w = q_rot(ref_quat, close_loc)
        psi_0 = math.atan2(float(close_ref_w[1]), float(close_ref_w[0]))
        psi_des = math.atan2(float(v_2d[1]), float(v_2d[0]))
        dpsi = ((psi_des - psi_0 + 0.5 * math.pi) % math.pi) - 0.5 * math.pi
        q_yaw = np.array([math.cos(0.5 * dpsi), 0.0, 0.0, math.sin(0.5 * dpsi)], dtype=float)
        q_des = q_mul(q_yaw, ref_quat)
        if (not hasattr(self.m, 'can_reach')
                or (self.m.can_reach(grasp_pos + np.array([0.0, 0.0, 0.12]), q_des)
                    and self.m.can_reach(grasp_pos, q_des))):
            return grasp_pos, q_des
        return grasp_pos, ref_quat

    def _cv_pose_world(self):
        """CV(/vision/detect)가 전달한 base_link 기준 (x, y, z, yaw)를 실시간 월드 좌표와 주축 벡터로 변환한다."""
        if not self.cv_pose:
            return None
        base = world_pose(robot_base_path(self.rcfg))
        if base is None:
            return None
        import math
        cx, cy, cz, cyaw = self.cv_pose
        p_w = base[0] + q_rot(base[1], np.array([float(cx), float(cy), float(cz)], dtype=float))
        if not (np.all(np.isfinite(p_w)) and 0.35 < float(p_w[2]) < 1.35):
            return None
        u_w = None
        if cyaw is not None and math.isfinite(cyaw):
            u_b = np.array([math.cos(float(cyaw)), math.sin(float(cyaw)), 0.0], dtype=float)
            u_w3 = q_rot(yaw_quat(base[1]), u_b)
            n = float(np.linalg.norm(u_w3[:2]))
            if n > 1e-6:
                u_w = u_w3[:2] / n
        return p_w, u_w

    def _quat_align_closing_to_axis(self, v_2d: np.ndarray, ref_quat: np.ndarray):
        """검증된 하향 자세(ref_quat)의 닫힘축을 목표 닫힘축(±v_2d)에 최소 Z회전(±90°)으로 정렬한다."""
        import math
        rprim = self.rcfg['prim']
        p_tcp, q_tcp = world_pose(self.rcfg['tcp_prim'])
        p_lpad, _ = world_pose(f'{rprim}/gripper_left_inner_finger_pad')
        p_rpad, _ = world_pose(f'{rprim}/gripper_right_inner_finger_pad')
        if any(x is None for x in (p_tcp, p_lpad, p_rpad)):
            return ref_quat
        R_tcp = _quat_to_rotm(q_tcp)
        close_loc = R_tcp.T @ (p_rpad - p_lpad)
        close_loc /= max(1e-9, float(np.linalg.norm(close_loc)))
        close_ref_w = q_rot(ref_quat, close_loc)
        psi_0 = math.atan2(float(close_ref_w[1]), float(close_ref_w[0]))
        psi_des = math.atan2(float(v_2d[1]), float(v_2d[0]))
        dpsi = ((psi_des - psi_0 + 0.5 * math.pi) % math.pi) - 0.5 * math.pi
        q_yaw = np.array([math.cos(0.5 * dpsi), 0.0, 0.0, math.sin(0.5 * dpsi)], dtype=float)
        return q_mul(q_yaw, ref_quat)

    def _surface_below(self, z):
        """물체(z) 바로 아래 작업면: 공구 정리대 0.80 m 또는 작업자 작업대(place_targets.tray z − 0.02 = 0.45 m)."""
        tray = float(((self.cfg.get('place_targets') or {}).get('tray') or {}).get('offset', [0, 0, 0.47])[2]) - 0.02
        below = [s for s in (TOOL_TABLE_Z, tray) if s <= z + 0.01]
        return max(below) if below else min(TOOL_TABLE_Z, tray)

    # pick
    def _goto_item(self, dz):
        if self._grab_pos is None:            # 위치·자세는 처음 한 번 CV 탐지 좌표(우선) 또는 실시간 3D 형상에서 계산
            cv_w = None if self.attach else self._cv_pose_world()
            if cv_w is not None:
                p_cv, u_cv = cv_w
                tcp_z = (float(p_cv[2]) - TOOLBOX_BODY_DEPTH if self.arg in TOOLBOX_ITEMS else
                         max(self._surface_below(float(p_cv[2])) + 0.034, float(p_cv[2]) + 0.024))
                if self.arg in TOOLBOX_ITEMS and (u_cv is None or tcp_z <= self._surface_below(float(p_cv[2]))):
                    self.reason = 'toolbox_body_pose_invalid'
                    return 'fail'
                grasp_pos = np.array([float(p_cv[0]), float(p_cv[1]), float(tcp_z)], dtype=float)
                if u_cv is not None:
                    v_cv = np.array([-u_cv[1], u_cv[0]], dtype=float)
                    q_des = self._quat_align_closing_to_axis(v_cv, self.quat)
                else:
                    q_des = self.quat
                if (not hasattr(self.m, 'can_reach')
                        or (self.m.can_reach(grasp_pos + np.array([0.0, 0.0, 0.12]), q_des)
                            and self.m.can_reach(grasp_pos, q_des))):
                    self._grab_pos, self._grab_quat = grasp_pos, q_des
                    print(
                        f'[arm_link] [{self.rcfg.get("name")}] CV 탐지 좌표로 상단 파지 계획: '
                        f'world={np.round(grasp_pos, 3).tolist()}',
                        flush=True,
                    )
            if self._grab_pos is None and self.arg in TOOLBOX_ITEMS:
                self.reason = 'toolbox_cv_pose_unreachable'
                return 'fail'
            if self._grab_pos is None and self.pick_path:
                p = world_pose(resolve_rigid_body_path(self.pick_path))
                if p is None:
                    self.reason = 'pick_prim_not_found'
                    return 'fail'
                gen = None if self.attach else self._compute_generalized_top_grasp(self.pick_path, self.quat)
                if gen is not None:
                    self._grab_pos, self._grab_quat = gen
                else:
                    self._grab_pos = p[0].copy()
                    if getattr(self, 'grasp_local_xy', None):
                        lx, ly = float(self.grasp_local_xy[0]), float(self.grasp_local_xy[1])
                        self._grab_pos += q_rot(yaw_quat(p[1]), np.array([lx, ly, 0.0]))
                    self._grab_pos[2] += getattr(self, 'grasp_z_offset', 0.0)
                    self._grab_quat = self.quat
            elif self._grab_pos is None:
                self._grab_pos = self._rel(self.pick_offset)
                self._grab_quat = self.quat
        return self.m.goto(self._grab_pos + np.array([0.0, 0.0, dz]), getattr(self, '_grab_quat', self.quat))

    def _tray_release_height(self):
        if self.arg in TOOLBOX_ITEMS:
            # Keep the item base just clear of the tray when opening.
            return float(self.held['toolbox_tcp_above_base']) + 0.008
        return 0.045

    def _goto_base_tray(self, dz):
        if self._base_tray_pos is None:
            tray_prim = self.rcfg.get('base_tray_prim', '')
            plate_prim = f'{tray_prim}/plate' if tray_prim else ''
            p = world_pose(plate_prim) or world_pose(tray_prim)
            if p is None:
                self.reason = 'base_tray_prim_not_found'
                return 'fail'
            pos = p[0].copy()
            tz = top_z(plate_prim) or top_z(tray_prim)
            if tz is not None:
                pos[2] = tz
            # 평행 그리퍼는 접근축 기준 180° 대칭 → 현재 손목에 가까운 쪽 자세를 골라 공구를 쥔 채 크게 휘두르지 않게 한다.
            self._base_tray_quat = self._nearest_sym_quat(
                q_mul(self.base_yaw, np.array([0.0, 1.0, 0.0, 0.0], dtype=float)))
            # 파지점이 물체 중심에서 치우친 만큼 TCP 놓기 위치를 보정해 물체 중심이 트레이 정중앙에 안착하게 한다.
            # (오프셋은 그리퍼 좌표계에서 재서 '놓을 때 자세'로 돌려 적용 · 손목이 돌아도 보정 방향이 맞게)
            mc_now = _mesh_center_and_z_bounds_world(self.held.get('item', ''))
            tcp_now = world_pose(self.rcfg['tcp_prim'])
            if self.arg not in TOOLBOX_ITEMS and mc_now is not None and tcp_now is not None:
                d_loc = q_rot(q_inv(tcp_now[1]), mc_now[0] - tcp_now[0])
                d_xy = np.clip(q_rot(self._base_tray_quat, d_loc)[:2], -0.07, 0.07)
                pos[0] -= float(d_xy[0])
                pos[1] -= float(d_xy[1])
            self._base_tray_pos = pos
        return self.m.goto(self._base_tray_pos + np.array([0.0, 0.0, dz]), self._base_tray_quat)

    def _nearest_sym_quat(self, q):
        """하향 자세 q 와 월드 Z축 180° 회전본 중 현재 TCP 자세에 더 가까운 쪽을 반환한다 (2F 그리퍼 대칭)."""
        q = np.asarray(q, dtype=float)
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return q
        q_flip = q_mul(np.array([0.0, 0.0, 0.0, 1.0]), q)
        return q_flip if abs(float(np.dot(q_flip, tcp[1]))) > abs(float(np.dot(q, tcp[1]))) else q

    def _goto_base_tray_item(self, dz):
        """PR #40 일반화 역방향 하역: 베이스 트레이 안 물체가 주행 중 어떤 위치·각도로 놓여 있든 실시간 PCA로 재정렬 파지한다."""
        tray_quat = q_mul(self.base_yaw, np.array([0.0, 1.0, 0.0, 0.0], dtype=float))
        if self.held.get('item_id') in TOOLBOX_ITEMS:
            saved = self.held.get('toolbox_tray_pose')
            if saved is None:
                self.reason = 'toolbox_tray_pose_unverifiable'
                return 'fail'
            if not getattr(self, '_toolbox_tray_checked', False):
                mc = _mesh_center_and_z_bounds_world(self.held['item'])
                expected = self.base_p + q_rot(self.base_yaw, self.held['toolbox_settled_center'])
                if mc is None or np.linalg.norm(mc[0] - expected) > 0.015:
                    self.reason = 'toolbox_tray_drift_unverifiable'
                    return 'fail'
                self._toolbox_tray_checked = True
            pos = self.base_p + q_rot(self.base_yaw, saved[0])
            return self.m.goto(pos + np.array([0., 0., dz]), q_mul(self.base_yaw, saved[1]))
        if not hasattr(self, '_tray_item_pos') or self._tray_item_pos is None:
            tray_prim = self.rcfg.get('base_tray_prim', '')
            plate_prim = f'{tray_prim}/plate' if tray_prim else ''
            gen = self._compute_generalized_top_grasp(self.held.get('item', ''), tray_quat, min_surf_z=None)
            if gen is not None:
                self._tray_item_pos, self._tray_item_quat = gen
            else:
                mc = _mesh_center_and_z_bounds_world(self.held.get('item', ''))
                if mc is not None:
                    c_xyz, z_lo, z_hi = mc
                    pos = c_xyz.copy()
                    pos[2] = max(float(tz) + 0.036, 0.5 * (z_lo + z_hi) + 0.022)
                else:
                    tp = world_pose(plate_prim) or world_pose(tray_prim)
                    if tp is None:
                        self.reason = 'base_tray_prim_not_found'
                        return 'fail'
                    pos = tp[0].copy()
                    pos[2] = float(tz) + 0.036
                self._tray_item_pos = pos
                self._tray_item_quat = tray_quat
        return self.m.goto(self._tray_item_pos + np.array([0.0, 0.0, dz]), getattr(self, '_tray_item_quat', tray_quat))

    def _mark_in_base_tray(self):
        # 그리퍼를 연 뒤 실제로 트레이 안에 안착했는지 확인하고서만 적재 완료로 기록한다 (떨어지면 실패)
        tray_prim = self.rcfg.get('base_tray_prim', '')
        item = self.held.get('item', '')
        box = _live_world_aabb(tray_prim) if tray_prim else None
        mc = _mesh_center_and_z_bounds_world(item) if item else None
        if box is None or mc is None:
            self.reason = 'tray_settle_unverifiable'
            self.held.clear()
            return 'fail'
        (lo, hi), (c, z_lo, _z_hi) = box, mc
        m = float(self.arm.get('tray_settle_margin_xy', 0.02))
        inside_xy = (lo[0] - m <= c[0] <= hi[0] + m) and (lo[1] - m <= c[1] <= hi[1] + m)
        on_tray = (lo[2] - 0.03) <= z_lo <= (hi[2] + float(self.arm.get('tray_settle_max_rise', 0.08)))
        if not (inside_xy and on_tray):
            print(f'[arm_link] [{self.rcfg.get("name")}] {self.arg} 트레이 안착 실패: '
                  f'item c=({c[0]:.3f},{c[1]:.3f}) z_lo={z_lo:.3f} tray x[{lo[0]:.3f},{hi[0]:.3f}] '
                  f'y[{lo[1]:.3f},{hi[1]:.3f}] z[{lo[2]:.3f},{hi[2]:.3f}]', flush=True)
            self.reason = 'toolbox_tray_settle_unverifiable' if self.arg in TOOLBOX_ITEMS else 'tray_settle_failed'
            self.held.clear()
            return 'fail'
        if self.arg in TOOLBOX_ITEMS:
            qr = q_inv(self.base_yaw)
            self.held['toolbox_tray_pose'] = (
                q_rot(qr, self._base_tray_pos + np.array([0., 0., self._tray_release_height() - 0.008]) - self.base_p),
                q_mul(qr, self._base_tray_quat),
            )
            self.held['toolbox_settled_center'] = q_rot(qr, c - self.base_p)
        self.held['in_base_tray'] = True
        self.held['item_id'] = self.arg
        self.held['approach'] = getattr(self, 'approach', 'top')
        print(f'[arm_link] [{self.rcfg.get("name")}] {self.arg} 로봇 베이스 트레이 적재 완료', flush=True)
        return 'done'

    def _side_quat_for_dir(self, aw: np.ndarray, ref_pos: np.ndarray):
        """수평 접근 단위벡터 aw 에 대해 D455 카메라 간섭이 없고 IK 도달 가능한 측면 파지 쿼터니언 및 패드 중심 보정량(pad_center_app)을 반환한다."""
        rprim = self.rcfg['prim']
        p_tcp, q_tcp = world_pose(self.rcfg['tcp_prim'])
        p_lpad, _ = world_pose(f'{rprim}/gripper_left_inner_finger_pad')
        p_rpad, _ = world_pose(f'{rprim}/gripper_right_inner_finger_pad')
        p_gbase, _ = world_pose(f'{rprim}/gripper_robotiq_140_base_link')
        R_tcp = _quat_to_rotm(q_tcp)
        close_loc = R_tcp.T @ (p_rpad - p_lpad)
        close_loc /= np.linalg.norm(close_loc)
        app_loc = R_tcp.T @ (p_tcp - p_gbase)
        app_loc -= np.dot(app_loc, close_loc) * close_loc
        app_loc /= np.linalg.norm(app_loc)
        width_loc = np.cross(app_loc, close_loc)
        width_loc /= np.linalg.norm(width_loc)
        B_t = np.column_stack([app_loc, close_loc, width_loc])
        pad_center_app = float(np.dot(0.5 * (p_lpad + p_rpad) - p_tcp, R_tcp @ app_loc))

        p_cam = world_pose(f'{rprim}/d455_mount_link') or world_pose(f'{rprim}/d455_bracket_link')
        cam_loc = (R_tcp.T @ (p_cam[0] - p_gbase)) if p_cam is not None else width_loc

        aw_u = np.array([aw[0], aw[1], -0.15], dtype=float)
        aw_u /= max(1e-9, float(np.linalg.norm(aw_u)))
        ah = np.array([aw[0], aw[1], 0.0], dtype=float)
        ah /= max(1e-9, float(np.linalg.norm(ah)))
        cw_a = np.array([-ah[1], ah[0], 0.0], dtype=float)
        pg = np.asarray(ref_pos, dtype=float) - pad_center_app * aw_u

        cands = []
        for cws in (cw_a, -cw_a):
            B_w = np.column_stack([aw_u, cws, np.cross(aw_u, cws)])
            R_des = B_w @ B_t.T
            q_des = _rotm_to_quat(R_des)
            cam_z = float((R_des @ cam_loc)[2])
            cands.append((cam_z, q_des))
        cands.sort(key=lambda x: x[0])
        for _, q_cand in cands:
            if (hasattr(self.m, 'can_reach')
                    and self.m.can_reach(pg - 0.13 * aw_u, q_cand)
                    and self.m.can_reach(pg, q_cand)
                    and self.m.can_reach(pg + np.array([0.0, 0.0, 0.16]), q_cand)):
                return pg, aw_u, q_cand
        return pg, aw_u, cands[0][1]

    def _goto_side_item(self, d_along: float, dz: float):
        if not hasattr(self, '_side_grab_info') or self._side_grab_info is None:
            cv_w = self._cv_pose_world()
            if cv_w is not None:
                p_cv, u_cv = cv_w
                z_min = self._surface_below(float(p_cv[2]))
                neck = np.array([float(p_cv[0]), float(p_cv[1]), max(z_min + 0.075, min(z_min + 0.105, float(p_cv[2]) - 0.02))], dtype=float)
                barrel_u = u_cv if u_cv is not None else q_rot(self.base_yaw, np.array([1.0, 0.0, 0.0]))[:2]
                print(
                    f'[arm_link] [{self.rcfg.get("name")}] CV 탐지 좌표로 측면 파지 계획: '
                    f'neck={np.round(neck, 3).tolist()}',
                    flush=True,
                )
            else:
                neck, z_min, barrel_u = _extract_side_neck_world(self.pick_path or self.item_path)
                if neck is None:
                    self.reason = 'pick_prim_not_found'
                    return 'fail'
            # 드릴 배럴 전후축(±b0: 손잡이 등쪽 진입 -> 좁은 3.5cm 좌우 옆면 파지)을 최우선 탐색하고, 불가 시 수직 측면(±p0) 폴백
            b0 = np.array([barrel_u[0], barrel_u[1], 0.0], dtype=float)
            b0 /= max(1e-9, float(np.linalg.norm(b0)))
            p0 = np.array([-b0[1], b0[0], 0.0], dtype=float)
            ur_p = world_pose(f"{self.rcfg['prim']}/ur_base_link")
            ur_xy = ur_p[0][:2] if ur_p is not None else self.base_p[:2]
            to_item = neck[:2] - ur_xy
            if float(np.dot(b0[:2], to_item)) < 0.0:
                b0 = -b0
            if float(np.dot(p0[:2], to_item)) < 0.0:
                p0 = -p0
            chosen = None
            for aw_cand in (b0, p0, -b0, -p0):
                pg, aw_u, sq = self._side_quat_for_dir(aw_cand, neck)
                if (not hasattr(self.m, 'can_reach')
                        or (self.m.can_reach(pg - 0.15 * aw_u, sq) and self.m.can_reach(pg, sq))):
                    chosen = (pg, aw_u, sq)
                    break
            if chosen is None:
                chosen = self._side_quat_for_dir(b0, neck)
            pg, aw_u, sq = chosen
            self._side_grab_info = (pg, aw_u, sq, float(neck[2] - z_min))
        pg, aw_u, sq, _ = self._side_grab_info
        return self.m.goto(pg + float(d_along) * aw_u + np.array([0.0, 0.0, float(dz)]), sq)

    def _grab_side(self):
        r = self._grab()
        if r == 'done' and hasattr(self, '_side_grab_info') and self._side_grab_info is not None:
            self.held['neck_h'] = self._side_grab_info[3]
            self.held['approach'] = 'side'
        return r

    def _choose_rear_side_pose(self, ref: np.ndarray):
        """후방 베이스 트레이((-0.20, 0.0)m)에 대해 UR10e 받침대 간섭 없이 IK 도달 가능한 측면 접근 방향을 자동 선택한다."""
        cand_local_dirs = (
            [0.0, -1.0, 0.0],
            [-0.42, -0.907, 0.0],
            [-0.707, -0.707, 0.0],
            [0.0, 1.0, 0.0],
            [-0.42, 0.907, 0.0],
            [-1.0, 0.0, 0.0],
        )
        fallback = None
        for dloc in cand_local_dirs:
            aw = q_rot(self.base_yaw, np.array(dloc, dtype=float))
            aw[2] = 0.0
            aw /= max(1e-9, float(np.linalg.norm(aw)))
            pt, aw_u, sq = self._side_quat_for_dir(aw, ref)
            if fallback is None:
                fallback = (pt, aw_u, sq)
            if (hasattr(self.m, 'can_reach')
                    and self.m.can_reach(pt + np.array([0.0, 0.0, 0.15]), sq)
                    and self.m.can_reach(pt + np.array([0.0, 0.0, 0.015]), sq)
                    and self.m.can_reach(pt - 0.13 * aw_u + np.array([0.0, 0.0, 0.14]), sq)):
                return pt, aw_u, sq
        return fallback

    def _goto_side_base_tray(self, d_along: float, dz: float):
        if not hasattr(self, '_side_tray_place_info') or self._side_tray_place_info is None:
            tray_prim = self.rcfg.get('base_tray_prim', '')
            plate_prim = f'{tray_prim}/plate' if tray_prim else ''
            p = world_pose(plate_prim) or world_pose(tray_prim)
            if p is None:
                self.reason = 'base_tray_prim_not_found'
                return 'fail'
            tz = top_z(plate_prim) or top_z(tray_prim) or float(p[0][2])
            neck_h = float(self.held.get('neck_h', 0.082))
            ref = np.array([float(p[0][0]), float(p[0][1]), float(tz) + neck_h])
            self._side_tray_place_info = self._choose_rear_side_pose(ref)
        pt, aw_u, sq_rear = self._side_tray_place_info
        return self.m.goto(pt + float(d_along) * aw_u + np.array([0.0, 0.0, float(dz)]), sq_rear)

    def _goto_side_tray_item(self, d_along: float, dz: float):
        if not hasattr(self, '_side_tray_pick_info') or self._side_tray_pick_info is None:
            neck, z_min, barrel_u = _extract_side_neck_world(self.held.get('item', ''))
            if neck is None:
                self.reason = 'item_prim_not_found'
                return 'fail'
            b0 = np.array([barrel_u[0], barrel_u[1], 0.0], dtype=float)
            b0 /= max(1e-9, float(np.linalg.norm(b0)))
            p0 = np.array([-b0[1], b0[0], 0.0], dtype=float)
            chosen = None
            for aw_cand in (b0, -b0, p0, -p0):
                pt, aw_u, sq = self._side_quat_for_dir(aw_cand, neck)
                if (hasattr(self.m, 'can_reach')
                        and self.m.can_reach(pt - 0.13 * aw_u + np.array([0.0, 0.0, 0.13]), sq)
                        and self.m.can_reach(pt - 0.13 * aw_u, sq)
                        and self.m.can_reach(pt, sq)
                        and self.m.can_reach(pt + np.array([0.0, 0.0, 0.18]), sq)):
                    chosen = (pt, aw_u, sq)
                    break
            if chosen is None:
                chosen = self._choose_rear_side_pose(neck)
            pg, aw_u, sq_rear = chosen
            self._side_tray_pick_info = (pg, aw_u, sq_rear, float(neck[2] - z_min))
            self.held['neck_h'] = float(neck[2] - z_min)
            obj = world_pose(resolve_rigid_body_path(self.held.get('item', '')))
            tcp_now = world_pose(self.rcfg['tcp_prim'])
            if obj is not None and tcp_now is not None:
                self.held['rel0'] = q_rot(q_inv(tcp_now[1]), obj[0] - tcp_now[0])
        pg, aw_u, sq_rear, _ = self._side_tray_pick_info
        return self.m.goto(pg + float(d_along) * aw_u + np.array([0.0, 0.0, float(dz)]), sq_rear)

    def _goto_side_place(self, d_along: float, dz: float):
        if not hasattr(self, '_side_workplace_info') or self._side_workplace_info is None:
            if 'offset' in self.target:
                pos = self._rel(self.target['offset'])
                surf_z = float(self.target['offset'][2]) - 0.02
            else:
                p = world_pose(self.target['prim'])
                if p is None:
                    self.reason = 'place_prim_not_found'
                    return 'fail'
                pos = p[0].copy()
                surf_z = float(top_z(self.target['prim']) or pos[2])
            self._apply_scan_slot(pos)
            neck_h = float(self.held.get('neck_h', 0.082))
            aw = q_rot(self.base_yaw, np.array([1.0, 0.0, 0.0]))
            aw[2] = 0.0
            aw /= max(1e-9, float(np.linalg.norm(aw)))
            ref = np.array([float(pos[0]), float(pos[1]), surf_z + neck_h])
            pl, aw_u, sq = self._side_quat_for_dir(aw, ref)
            self._side_workplace_info = (pl, aw_u, sq)
            self._place_pos = np.array([float(pos[0]), float(pos[1]), surf_z], dtype=float)   # _verify_place 기준
            self._place_surface_z = float(surf_z)
        pl, aw_u, sq = self._side_workplace_info
        return self.m.goto(pl + float(d_along) * aw_u + np.array([0.0, 0.0, float(dz)]), sq)

    def _check_toolbox_regrasp(self):
        if self.held.get('item_id') not in TOOLBOX_ITEMS:
            return 'done'
        if self._check_grasp() != 'done':
            self.reason = 'toolbox_regrasp_unverifiable'
            return 'fail'
        return 'done'

    def _grab_from_tray(self):
        rb_item = self.held.get('item_rb') or resolve_rigid_body_path(self.held.get('item', ''))
        obj = world_pose(rb_item)
        tcp_now = world_pose(self.rcfg['tcp_prim'])
        if obj is not None and tcp_now is not None:
            self.held['rel0'] = q_rot(q_inv(tcp_now[1]), obj[0] - tcp_now[0])
        if self.held.get('item_id') in TOOLBOX_ITEMS:
            mc = _mesh_center_and_z_bounds_world(self.held['item'])
            if mc is None:
                self.reason = 'toolbox_regrasp_unverifiable'
                return 'fail'
            self.held['z0'] = float(mc[1])
        self.held['item_rb'] = rb_item
        self.held['in_base_tray'] = False
        return 'done'

    def _grab(self):
        if self.teleport:                    # 그리퍼 안으로 순간이동 (물체가 어디 있든 · 없으면 만듦)
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is None:
                self.reason = 'tcp_prim_not_found'
                return 'fail'
            if not _valid(self.item_path):
                spawn_item(self.item_path, self.item_usd)
            set_kinematic(self.item_path, True)
            down = q_rot(tcp[1], np.array([0.0, 0.0, self.arm.get('teleport_drop', 0.03)]))
            set_world_pose(self.item_path, tcp[0] + down, tcp[1])
        rb_item = resolve_rigid_body_path(self.item_path)
        obj = world_pose(rb_item)
        if obj is None:
            self.reason = 'item_prim_not_found'
            return 'fail'
        if self.attach:
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is None:
                self.reason = 'tcp_prim_not_found'
                return 'fail'
            set_kinematic(rb_item, True)
            qi = q_inv(tcp[1])               # 그리퍼 기준 물체 상대 위치 저장
            self.held['offset'] = (q_rot(qi, obj[0] - tcp[0]), q_mul(qi, obj[1]))
        self.held['item'] = self.item_path
        self.held['item_rb'] = rb_item
        self.held['item_id'] = self.arg
        mc0 = _mesh_center_and_z_bounds_world(self.item_path)
        self.held['z0'] = float(mc0[1]) if mc0 is not None else float(obj[0][2])
        if self.arg in TOOLBOX_ITEMS:
            if mc0 is None or self._grab_pos is None:
                self.reason = 'toolbox_grasp_unverifiable'
                return 'fail'
            self.held['toolbox_tcp_above_base'] = float(self._grab_pos[2] - self._surface_below(float(self._grab_pos[2])))
        tcp_now = world_pose(self.rcfg['tcp_prim'])
        if tcp_now is not None:
            self.held['rel0'] = q_rot(q_inv(tcp_now[1]), obj[0] - tcp_now[0])
        return 'done'

    def _slip_reflex(self):
        if not hasattr(self.m, 'tighten_grip') or 'rel0' not in self.held:
            return
        tcp = world_pose(self.rcfg['tcp_prim'])
        rb_item = self.held.get('item_rb') or resolve_rigid_body_path(self.held.get('item', ''))
        obj = world_pose(rb_item)
        if tcp is None or obj is None:
            return
        rel_now = q_rot(q_inv(tcp[1]), obj[0] - tcp[0])
        slip = float(np.linalg.norm(rel_now - self.held['rel0']))
        now = time.monotonic()
        if 0.0025 < slip < 0.12 and now - getattr(self, '_last_reflex_t', 0.0) > 0.25:
            self._last_reflex_t = now
            self.held['rel0'] = rel_now
            self.m.tighten_grip(0.012)

    def _check_grasp(self):
        if self.attach:
            return 'done'                    # 붙였으므로 성공으로 본다
        rb_item = self.held.get('item_rb') or resolve_rigid_body_path(self.held.get('item', ''))
        mc = _mesh_center_and_z_bounds_world(self.held['item'])
        pose = world_pose(rb_item)
        cur_z = float(mc[1]) if mc is not None else (float(pose[0][2]) if pose is not None else -999.0)
        if pose is None or cur_z - self.held['z0'] < 0.035:
            self.held.clear()
            self.reason = 'toolbox_grasp_unverifiable' if self.arg in TOOLBOX_ITEMS else 'grasp_lost'
            return 'fail'
        return 'done'

    def _follow(self):
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None or 'offset' not in self.held:
            return
        dp, dq = self.held['offset']
        set_world_pose(self.held['item'], tcp[0] + q_rot(tcp[1], dp), q_mul(tcp[1], dq))

    # place
    def _goto_place(self, dz):
        if getattr(self, '_place_quat', None) is None:
            self._place_quat = (self._nearest_sym_quat(q_mul(self.base_yaw, np.array([0.0, 1.0, 0.0, 0.0], dtype=float)))
                                if not self.attach else self.quat)
        place_q = self._place_quat
        if self._place_pos is None:
            if 'offset' in self.target:                      # 로봇 기준 [앞, 왼쪽, 높이]
                pos = self._rel(self.target['offset'])
            else:
                p = world_pose(self.target['prim'])
                if p is None:
                    self.reason = 'place_prim_not_found'
                    return 'fail'
                pos = p[0].copy()
                top = top_z(self.target['prim'])             # 모양 있으면 윗면, 빈 Xform 이면 그 높이
                pos[2] = (top if top is not None else pos[2])
            self._apply_scan_slot(pos)
            self._place_surface_z = float(pos[2])
            pos[2] += self.target.get('above', 0.03)
            if self.held.get('item_id') in TOOLBOX_ITEMS:
                pos[2] += self.held['toolbox_tcp_above_base']
            if 'offset' in self.held:        # 물체가 그리퍼보다 아래로 매달린 만큼 그리퍼를 올림
                pos[2] -= q_rot(self.quat, self.held['offset'][0])[2]
            self._place_pos = pos
        return self.m.goto(self._place_pos + np.array([0.0, 0.0, dz]), place_q)

    def _verify_place(self):
        """하역 후(그리퍼를 연 뒤 팔을 들어 올린 시점) 물체가 목표 표면 위에 남아 있는지 확인한다."""
        if self.attach:
            return 'done'
        path = getattr(self, '_released_item', None)
        surf = getattr(self, '_place_surface_z', None)
        mc = _mesh_center_and_z_bounds_world(path) if path else None
        if mc is None or surf is None or self._place_pos is None:
            self.reason = 'place_settle_unverifiable'
            return 'fail'
        c, z_lo, _ = mc
        dxy = float(np.hypot(c[0] - self._place_pos[0], c[1] - self._place_pos[1]))
        tol_xy = float(self.arm.get('place_settle_tol_xy', 0.15))
        if dxy > tol_xy or not (surf - 0.05 <= z_lo <= surf + 0.10):
            print(f'[arm_link] [{self.rcfg.get("name")}] {self.arg} 하역 안착 실패: dxy={dxy:.3f} m '
                  f'z_lo={z_lo:.3f} surface={surf:.3f}', flush=True)
            self.reason = ('toolbox_place_settle_unverifiable'
                           if self._released_item_id in TOOLBOX_ITEMS else 'place_settle_failed')
            return 'fail'
        return 'done'

    def _release(self):
        path = self.held.get('item')
        self._released_item = path
        self._released_item_id = self.held.get('item_id')
        self.held.clear()
        if path and self.attach:
            set_kinematic(path, False)       # 물리 다시 켜면 그 자리에 내려앉음
        return 'done'
