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
    def __init__(self, ns: str, *, local_only=False):
        if rclpy is None:
            raise ImportError('rclpy 가 없습니다 (isaacsim.ros2.bridge 확장을 먼저 켜세요)')
        if not rclpy.ok():
            rclpy.init()
        self.ns = ns
        self.node = rclpy.create_node(f'isaac_arm_link_{ns}')
        self.pub = self.node.create_publisher(String, f'/{ns}/{ARM_RESULT}', 10)
        if not local_only:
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
        if len(parts) >= 2 and parts[1] in ('pick_cv', 'toolbox_approach_cv', 'toolbox_batch_pick_cv', 'retail_pick_cv'):
            op = parts[1].removesuffix('_cv')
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
            parts = [parts[0], op, parts[2], repr(x), repr(y), repr(z), repr(yaw)]
        if len(parts) < 3 or parts[1] not in ('pick', 'place', 'toolbox_approach', 'toolbox_batch_pick', 'toolbox_batch_return', 'retail_pick'):
            print(f'[arm_link] 형식 오류 무시: "{msg.data}"')
            return
        cid, op, arg = parts[0], parts[1], parts[2]
        cv_pose = None
        if op in ('pick', 'toolbox_approach', 'toolbox_batch_pick', 'retail_pick') and len(parts) >= 6:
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
def toolbox_slot_seated(robot_cfg, payload):
    """Compare the live payload against the settled pose recorded at insertion."""
    slot_prim = robot_cfg.get('base_tray_slots', {}).get(payload.get('item_id'))
    slot = world_pose(slot_prim) if slot_prim else None
    body_offset = payload.get('toolbox_slot_body_offset')
    if slot is None or body_offset is None or not payload.get('in_base_tray'):
        return False
    slot_pos, slot_q = slot
    body = world_pose(payload['item_rb'])
    # A coordinate-wise mesh median changes under rotation. The rigid-body origin
    # is a fixed point on the load and can be compared in the moving pocket frame.
    expected = slot_pos + q_rot(slot_q, body_offset)
    expected_q = q_mul(slot_q, payload['toolbox_slot_orientation'])
    return (body is not None and np.linalg.norm(body[0] - expected) <= 0.015
            and abs(float(np.dot(body[1], expected_q))) >= np.cos(np.deg2rad(2.5)))


def toolbox_regrasp_target(robot_cfg, payload, *, max_shift_m=0.04, max_tilt_deg=10.0):
    """World TCP pose that repeats the insertion grasp on the toolbox where it now rests in its pocket.

    The box has play in the pocket and shifts while the base drives, so the grasp recorded at
    insertion is replayed in the box frame instead of the pocket frame. Returns
    (position, quaternion, shift_m, tilt_deg), or None when the box left its pocket.
    """
    slot_prim = robot_cfg.get('base_tray_slots', {}).get(payload.get('item_id'))
    slot = world_pose(slot_prim) if slot_prim else None
    grasp = payload.get('toolbox_slot_pose')
    body_offset = payload.get('toolbox_slot_body_offset')
    body_orientation = payload.get('toolbox_slot_orientation')
    if (slot is None or grasp is None or body_offset is None or body_orientation is None
            or not payload.get('in_base_tray')):
        return None
    body = world_pose(payload['item_rb'])
    if body is None:
        return None
    slot_pos, slot_q = slot
    shift = float(np.linalg.norm(body[0] - (slot_pos + q_rot(slot_q, body_offset))))
    alignment = abs(float(np.dot(body[1], q_mul(slot_q, body_orientation))))
    tilt = float(np.rad2deg(2.0 * np.arccos(np.clip(alignment, 0.0, 1.0))))
    if shift > max_shift_m or tilt > max_tilt_deg:
        return None
    to_body = q_inv(body_orientation)
    grasp_pos = q_rot(to_body, grasp[0] - body_offset)
    grasp_q = q_mul(to_body, grasp[1])
    return body[0] + q_rot(body[1], grasp_pos), q_mul(body[1], grasp_q), shift, tilt


def toolbox_close_command(tick, hold_rad, finger_history, *, rate_rad=0.03, settle_ticks=12, still_rad=0.002):
    """Finger command for tick `tick` (1-based, one per physics step) and whether the clamp has settled.

    The command ramps to `hold_rad` and stays there. The clamp counts as settled once the ramp has
    been finished for `settle_ticks` and the finger moved less than `still_rad` over the last four.
    """
    command = min(float(hold_rad), rate_rad * tick)
    ramp_ticks = int(np.ceil(float(hold_rad) / rate_rad))
    recent = finger_history[-4:]
    still = len(recent) == 4 and max(recent) - min(recent) < still_rad
    return command, tick >= ramp_ticks + settle_ticks and still


def home_result(pending, r):
    """접기 결과 r ('done' · 'fail' · 'running'=시간 초과)을 반영한 응답. 못 접었으면 성공으로 알리지 않는다."""
    if pending is None or r == 'done':
        return pending
    cid, _, reason = pending
    return cid, False, 'stop_home_failed' if reason == 'stopped' else 'home_failed'


class HomeTimer:
    """접기 · ArmTask 단계 시간 제한. sim 초(접기 20 s) 또는 wall 상한 중 먼저 (GPU 가 느려도 동작이 잘리지 않고, sim 이 멈춰도 끝난다)."""

    SIM_TIMEOUT = 20.0
    WALL_TIMEOUT = 90.0                   # pick_place_server 의 stop_timeout 보다 짧게 유지 (단일 PC 환경에선 REPAIR_ARM_WALL_TIMEOUT 로 확장 가능)

    def __init__(self, sim_now, wall_now, sim_timeout=SIM_TIMEOUT, wall_timeout=None):
        self.sim0, self.wall0 = sim_now, wall_now
        self.sim_timeout = sim_timeout
        if wall_timeout is None:
            env = os.environ.get('REPAIR_ARM_WALL_TIMEOUT', '').strip()
            wall_timeout = float(env) if env else self.WALL_TIMEOUT
        self.wall_timeout = wall_timeout

    def remaining(self, sim_now, wall_now):
        self.sim0 = min(self.sim0, sim_now)          # Stop → Play 로 sim 시간이 되감기면 다시 셈
        return min(self.sim_timeout - (sim_now - self.sim0),
                   self.wall_timeout - (wall_now - self.wall0))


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
    if not prim:
        return None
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
def robot_base_path(rcfg, stage=None):
    """주행하면 실제로 움직이는 몸체 prim. /World/robotN 루트는 스폰 자리에 남아 있어서 쓰면 안 됨."""
    if rcfg.get('base_prim'):
        return rcfg['base_prim']
    from pxr import Usd
    root = (stage if stage is not None else _stage()).GetPrimAtPath(rcfg.get('prim', ''))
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



# 0.80m 공구함 상판 모서리 회피용 고공 경유 자세 및 후방 베이스 트레이 선회 경유 자세 (task-876 실물리 검증 통과 값)
from shop_config import robot_model

_WAYPOINTS = robot_model()['waypoints_deg']
_TABLE_CLEAR_Q = np.deg2rad(_WAYPOINTS['table_clear'])
_BASE_TRAY_VIA_Q = np.deg2rad(_WAYPOINTS['tray_via'])
_SIDE_FRONT_VIA_Q = np.deg2rad(_WAYPOINTS['side_front'])
_SIDE_REAR_VIA_Q = np.deg2rad(_WAYPOINTS['side_rear'])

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

    def __init__(self, cid, op, arg, motion, robot_cfg, cfg, held, cv_pose=None):
        self.cid, self.op, self.arg = cid, op, arg
        self.m, self.rcfg, self.cfg = motion, robot_cfg, cfg
        self.held = held
        self.cv_pose = cv_pose
        self.arm = cfg['arm']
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
        from arm_skills import grasp, tray, workbench

        if self.op in ('tray_load', 'tray_retrieve'):
            return self._plan_tray_stage(tray)
        if self.op in ('pick', 'grasp'):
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


            side = not self.attach and self.approach == 'side'
            plan = grasp.side_grasp(self, _SIDE_FRONT_VIA_Q) if side else grasp.top_grasp(self, _TABLE_CLEAR_Q)
            if self.op == 'pick' and not self.attach and self.pick_to_base_tray and self.rcfg.get('base_tray_prim'):
                plan += self._tray_steps(tray, loading=True)
            return plan

        preset = 'rack' if self.arg.startswith('rack_slot:') else self.arg
        target = self.cfg['place_targets'].get(preset)
        if target is None:
            return self._fail_plan('unknown_preset')
        if not self.held.get('item'):
            return self._fail_plan('not_holding')
        self.target = target
        if self.held.get('in_base_tray'):
            if self.op == 'workbench_place':
                return self._fail_plan('retrieve_tray_first')
            plan = self._tray_steps(tray, loading=False)
            if self.held.get('approach') == 'side':
                return plan + workbench.place_side(self, _SIDE_FRONT_VIA_Q)
            return plan + workbench.place_top(self, _TABLE_CLEAR_Q)
        if self.op == 'workbench_place':
            if self.held.get('approach') == 'side':
                return workbench.place_side(self, _SIDE_FRONT_VIA_Q)
            return workbench.place_top(self, _TABLE_CLEAR_Q)
        return workbench.place_direct(self)

    def _tray_steps(self, tray, *, loading):
        if getattr(self, 'approach', self.held.get('approach')) == 'side':
            if loading:
                return tray.load_side(self, _SIDE_FRONT_VIA_Q, _SIDE_REAR_VIA_Q)
            return tray.retrieve_side(self, _SIDE_REAR_VIA_Q)
        if loading:
            return tray.load_top(self, _TABLE_CLEAR_Q, _BASE_TRAY_VIA_Q)
        return tray.retrieve_top(self, _BASE_TRAY_VIA_Q)

    def _plan_tray_stage(self, tray):
        if self.attach or not self.rcfg.get('base_tray_prim') or not self.held.get('item'):
            return self._fail_plan('physical_tray_state_required')
        loading = self.op == 'tray_load'
        if loading == bool(self.held.get('in_base_tray')):
            return self._fail_plan('invalid_tray_state')
        if loading and self.held.get('item_id') in TOOLBOX_ITEMS:
            return self._fail_plan('toolbox_pocket_insertion_required')
        self.arg = self.held.get('item_id', self.arg)
        self.approach = self.held.get('approach', 'top')
        return self._tray_steps(tray, loading=loading)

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
            if self.held.get('item_id') not in TOOLBOX_ITEMS:   # 공구상자는 검증된 고정 예압 유지 (테이퍼 몸통은 조일수록 밀려 나옴)
                self._slip_reflex()          # PR #35/PR #40 운반 중 미세 미끄러짐(2.5mm) 감지 시 즉시 예압 보강
        r = fn()
        if name.startswith('tray_pick') and r in ('done', 'fail'):
            self._log_tray_pick(name, r)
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
        """물체(z) 바로 아래 작업면: 공구 정리대의 USD 상판 또는 작업자 작업대(place_targets.tray z − 0.02 = 0.45 m)."""
        tray = float(((self.cfg.get('place_targets') or {}).get('tray') or {}).get('offset', [0, 0, 0.47])[2]) - 0.02
        table = top_z('/World/ToolTable/Top')
        surfaces = (table, tray) if table is not None else (tray,)
        below = [s for s in surfaces if s <= z + 0.01]
        return max(below) if below else min(surfaces)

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
            saved = self.held.get('toolbox_slot_pose')
            slot_prim = self.rcfg.get('base_tray_slots', {}).get(self.held['item_id'])
            slot = world_pose(slot_prim) if slot_prim else None
            if saved is None or slot is None:
                self.reason = 'toolbox_tray_pose_unverifiable'
                return 'fail'
            if not getattr(self, '_toolbox_tray_checked', False):
                target = toolbox_regrasp_target(self.rcfg, self.held)
                if target is None:
                    self.reason = 'toolbox_tray_drift_unverifiable'
                    return 'fail'
                self._toolbox_tray_checked = True
                # Fix the grasp target once per retrieval. The live poses shift by about 0.1 mm
                # per frame with the base, and goto() restarts its segment whenever the target
                # changes, so a live target never lets the arm leave the via pose.
                self._toolbox_tray_target = target[:2]
                print(f'[arm_link] [{self.rcfg["name"]}] 홈 안 공구상자 재파지 목표: 적재 때 대비 이동 '
                      f'{1000.0 * target[2]:.1f} mm · 회전 {target[3]:.1f}°', flush=True)
            pos, quat = self._toolbox_tray_target
            return self.m.goto(pos + np.array([0., 0., dz]), quat)
        if not hasattr(self, '_tray_item_pos') or self._tray_item_pos is None:
            tray_prim = self.rcfg.get('base_tray_prim', '')
            plate_prim = f'{tray_prim}/plate' if tray_prim else ''
            tray = world_pose(plate_prim) or world_pose(tray_prim)
            tz = top_z(plate_prim) or top_z(tray_prim) or (float(tray[0][2]) if tray else None)
            if tz is None:
                self.reason = 'tray_surface_missing'
                return 'fail'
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

    def _close_on_tray_item(self):
        """Close on the item for a pocket retrieval.

        A toolbox is clamped at the finger angle that held it when it was first picked. The generic
        close waits for the fingers to stall, and on the tapered toolbox body the pads slide up over
        the box before a stall is seen, so the gripper ends fully closed above it.
        """
        hold = self.held.get('toolbox_grip_hold') if self.held.get('item_id') in TOOLBOX_ITEMS else None
        if hold is None:
            return self.m.gripper(True)
        self._tray_close_ticks = getattr(self, '_tray_close_ticks', 0) + 1
        finger = float(self.m._positions(self.m.finger)[0])
        history = self.__dict__.setdefault('_tray_close_history', [])
        history.append(finger)
        command, settled = toolbox_close_command(self._tray_close_ticks, hold, history)
        opened, closed = self.m.opened, self.m.closed
        ratio = (command - float(opened[0])) / max(1e-6, float(closed[0] - opened[0]))
        self.m._finger_direct(opened + ratio * (closed - opened))
        if not settled:
            return 'running'
        self.m.grip_hold = hold
        self.m._gripping = True
        print(f'[arm_link] [{self.rcfg["name"]}] 홈 안 공구상자 닫기: 적재 때 유지각 {np.rad2deg(hold):.2f}° 재현 · '
              f'손가락 정지각 {np.rad2deg(finger):.2f}°', flush=True)
        return 'done'

    def _mark_in_base_tray(self):
        # 그리퍼를 연 뒤 실제로 트레이 안에 안착했는지 확인하고서만 적재 완료로 기록한다 (떨어지면 실패)
        tray_prim = self.rcfg.get('base_tray_prim', '')
        item = self.held.get('item', '')
        slot_size = self.rcfg.get('base_tray_slot_size')
        slot = world_pose(tray_prim) if slot_size else None
        box = _live_world_aabb(tray_prim) if tray_prim and not slot_size else None
        mc = _mesh_center_and_z_bounds_world(item) if item else None
        if mc is not None and slot is not None:
            c, z_lo, _ = mc
            local = q_rot(q_inv(slot[1]), c - slot[0])
            if (abs(local[0]) > slot_size[0] / 2 or abs(local[1]) > slot_size[1] / 2
                    or abs(z_lo - slot[0][2]) > 0.015):
                self.reason = 'pocket_settle_failed'
                self.held.clear()
                return 'fail'
            self.held.update(in_base_tray=True, item_id=self.arg, approach=self.approach)
            return 'done'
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

    def _log_tray_pick(self, name, result):
        """One line per pocket-retrieval step: gripper opening, TCP and item pose, and lift since the grab."""
        tcp = world_pose(self.rcfg['tcp_prim'])
        rb_item = self.held.get('item_rb') or resolve_rigid_body_path(self.held.get('item', ''))
        item = world_pose(rb_item) if rb_item else None
        mc = _mesh_center_and_z_bounds_world(self.held['item']) if self.held.get('item') else None
        finger = float(self.m._positions(self.m.finger)[0]) if hasattr(self.m, '_positions') else float('nan')
        z0 = self.held.get('z0')
        rise = None if (mc is None or z0 is None) else round(float(mc[1]) - float(z0), 4)
        print(f'[arm_link] [{self.rcfg["name"]}] {name} {result}: finger_rad={finger:.4f} '
              f'grip_hold={getattr(self.m, "grip_hold", None)} gripping={getattr(self.m, "_gripping", None)} '
              f'tcp_m={None if tcp is None else np.round(tcp[0], 4).tolist()} '
              f'item_m={None if item is None else np.round(item[0], 4).tolist()} '
              f'item_bottom_z_m={None if mc is None else round(float(mc[1]), 4)} rise_m={rise}', flush=True)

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
            pos = self._apply_scan_slot(pos)
            if pos is None:
                return 'fail'
            self._place_surface_z = float(pos[2])
            pos[2] += self.target.get('above', 0.03)
            if self.held.get('item_id') in TOOLBOX_ITEMS:
                pos[2] += self.held['toolbox_tcp_above_base']
            if 'offset' in self.held:        # 물체가 그리퍼보다 아래로 매달린 만큼 그리퍼를 올림
                pos[2] -= q_rot(self.quat, self.held['offset'][0])[2]
            self._place_pos = pos
        return self.m.goto(self._place_pos + np.array([0.0, 0.0, dz]), place_q)

    def _apply_scan_slot(self, pos):
        item = self.held.get('item_id')
        if (self.arg == 'rack' or self.arg.startswith('rack_slot:')) and item in TOOLBOX_ITEMS:
            if self.arg.startswith('rack_slot:'):
                from shop_config import resolve_toolbox_slot

                rack = resolve_toolbox_slot(item, self.arg.partition(':')[2])
            else:
                rack = self.cfg['unified_env']['toolbox_table_items'][item]
            pos[:2] = rack['xy']
            surface = top_z('/World/ToolTable/Top')
            if surface is None:
                self.reason = 'toolbox_return_surface_unverifiable'
                return None
            pos[2] = surface
        return pos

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
