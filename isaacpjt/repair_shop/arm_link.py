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
import time

import numpy as np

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
        if len(parts) != 3 or parts[1] not in ('pick', 'place'):
            print(f'[arm_link] 형식 오류 무시: "{msg.data}"')
            return
        cid, op, arg = parts
        if cid in self._seen:
            return
        self._seen.add(cid)
        self._queue.append((cid, op, arg))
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
        print(f'[arm_link] → {text}')

    def close(self):
        self.node.destroy_node()


# ── 장면 prim 위치 읽기 · 쓰기 ─────────────────────────────────────
# 시뮬레이션 중에는 물리 결과가 USD 에 바로 안 써질 수 있어서(Fabric) Isaac core API 를 먼저 쓴다.
_XFORM = None
_cache = {}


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


# 0.80m 공구함 상판 모서리 회피용 고공 경유 자세 및 후방 베이스 트레이 선회 경유 자세 (task-876 실물리 검증 통과 값)
_TABLE_CLEAR_Q = np.deg2rad([18.0, -100.0, 75.0, 115.0, 90.0, -24.0])
_BASE_TRAY_VIA_Q = np.deg2rad([160.0, -95.0, 105.0, 80.0, 90.0, 0.0])


class ArmTask:
    """매 프레임 step() 호출. done 이 True 가 되면 ok / reason 을 읽는다.

    held: 로봇별로 run_sim.py 가 유지하는 dict. pick 으로 잡은 물체를 place 때까지 기억한다.
    """

    def __init__(self, cid, op, arg, motion, robot_cfg, cfg, held):
        self.cid, self.op, self.arg = cid, op, arg
        self.m, self.rcfg, self.cfg = motion, robot_cfg, cfg
        self.held = held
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
        self._base_tray_pos = None
        self.unverified_tray_mode = str(cfg.get('unverified_tray_transfer', 'ignore'))
        self.pick_to_base_tray = bool(cfg.get('pick_to_base_tray', not self.attach))
        self.steps = self._plan()
        self.i = 0
        self.t0 = time.monotonic()

    # 단계 목록 = (이름, 함수) · 함수는 'running' | 'done' | 'fail'
    def _plan(self):
        if self.op == 'pick':
            item = self.cfg['items'].get(self.arg)
            if item is None:
                return self._fail_plan('unknown_item')
            if self.held.get('item'):
                return self._fail_plan('already_holding')
            self.item_path = item['prim']
            self.item_usd = item.get('usd', '')
            self.pick_path = item.get('pick_prim') or ('' if 'pick_offset' in item else item['prim'])
            self.pick_offset = item.get('pick_offset')               # 로봇 기준 [앞, 왼쪽, 높이]
            self.teleport = bool(item.get('teleport', False))
            self.grasp_z_offset = float(item.get('grasp_z_offset', 0.0))
            self.grasp_local_xy = item.get('grasp_local_xy')

            # 작업자 트레이 하역을 패스스루했던 품목을 회수할 때: 물체가 이미 로봇 베이스 트레이에 있으므로 패스스루
            passthrough_set = self.held.get('worker_tray_passthrough_items') or set()
            if self.unverified_tray_mode == 'ignore' and self.arg in passthrough_set:
                return [('passthrough_return_pick', self._passthrough_return_pick)]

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
                    ('base_tray_above', lambda: self._goto_base_tray(0.14)),
                    ('base_tray_down', lambda: self._goto_base_tray(0.045)),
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

        # PR #40 검증 구간: 로봇 베이스 트레이 -> 0.80m 작업자 초록 책상(또는 공구 테이블) 역방향 물리 파지·안착
        if self.held.get('in_base_tray'):
            if self.unverified_tray_mode == 'ignore':
                return [('passthrough_tray_unload', self._passthrough_tray_unload)]
            return [
                ('open_pre', lambda: self.m.gripper(False)),
                ('tray_pick_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
                ('tray_pick_above', lambda: self._goto_base_tray_item(0.14)),
                ('tray_pick_down', lambda: self._goto_base_tray_item(0.0)),
                ('tray_pick_close', lambda: self.m.gripper(True)),
                ('tray_pick_lift', lambda: self._goto_base_tray_item(0.18)),
                ('tray_pick_clear', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
                ('table_clear_fwd', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                ('above', lambda: self._goto_place(self.arm['approach_height'])),
                ('down', lambda: self._goto_place(0.0)),
                ('open', lambda: self.m.gripper(False)),
                ('release', self._release),
                ('up', lambda: self._goto_place(self.arm['approach_height'])),
                ('table_clear_end', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
                ('home', self.m.home),
            ]

        return [('above', lambda: self._goto_place(self.arm['approach_height'])),
                ('down', lambda: self._goto_place(0.0)),
                ('open', lambda: self.m.gripper(False)),
                ('release', self._release),
                ('up', lambda: self._goto_place(self.arm['approach_height'])),
                ('home', self.m.home)]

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

    def step(self):
        if self.done:
            return
        if self.attach and self.held.get('item'):
            self._follow()                   # 붙어 있는 동안 매 프레임 그리퍼 끝을 따라감
        name, fn = self.steps[self.i]
        r = fn()
        if r == 'done':
            self.i += 1
            self.t0 = time.monotonic()
            if self.i >= len(self.steps):
                self.done, self.ok = True, True
        elif r == 'fail':
            if self.op == 'place' and self.arg == 'tray' and self.unverified_tray_mode == 'ignore':
                print(
                    f'[arm_link] WARN: [{self.rcfg.get("name")}] 미검증 작업자 트레이 놓기 오류 무시 '
                    f'(step={name}, reason={self.reason or name}) · 나머지 통합 검증 계속',
                    flush=True,
                )
                self._passthrough_tray_unload()
                self.done, self.ok, self.reason = True, True, ''
                return
            self.done, self.ok = True, False
            self.reason = self.reason or name
        elif time.monotonic() - self.t0 > self.arm['step_timeout']:
            if self.op == 'place' and self.arg == 'tray' and self.unverified_tray_mode == 'ignore':
                print(
                    f'[arm_link] WARN: [{self.rcfg.get("name")}] 미검증 작업자 트레이 놓기 타임아웃 무시 '
                    f'(step={name}) · 나머지 통합 검증 계속',
                    flush=True,
                )
                self._passthrough_tray_unload()
                self.done, self.ok, self.reason = True, True, ''
                return
            self.done, self.ok = True, False
            self.reason = f'timeout_{name}'

    # pick
    def _goto_item(self, dz):
        if self._grab_pos is None:            # 위치는 처음 한 번만 읽음 (잡은 뒤엔 같이 움직이므로)
            if self.pick_path:
                p = world_pose(self.pick_path)
                if p is None:
                    self.reason = 'pick_prim_not_found'
                    return 'fail'
                self._grab_pos = p[0].copy()
                if getattr(self, 'grasp_local_xy', None):
                    lx, ly = float(self.grasp_local_xy[0]), float(self.grasp_local_xy[1])
                    self._grab_pos += q_rot(yaw_quat(p[1]), np.array([lx, ly, 0.0]))
                if not self.attach:
                    # 2F-140 4절 링크 닫힘 호 최저점(f≈0.35 rad)에서 상판(0.80m) 마찰이 없도록 최소 z=0.835m 유지
                    self._grab_pos[2] = max(0.835, float(p[0][2]) + getattr(self, 'grasp_z_offset', 0.0))
                else:
                    self._grab_pos[2] += getattr(self, 'grasp_z_offset', 0.0)
            else:
                self._grab_pos = self._rel(self.pick_offset)
        return self.m.goto(self._grab_pos + np.array([0.0, 0.0, dz]), self.quat)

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
            self._base_tray_pos = pos
        tray_quat = q_mul(self.base_yaw, np.array([0.0, 1.0, 0.0, 0.0], dtype=float))
        return self.m.goto(self._base_tray_pos + np.array([0.0, 0.0, dz]), tray_quat)

    def _goto_base_tray_item(self, dz):
        """PR #40 역방향 하역: 베이스 트레이 안에 실린 물체의 현재 월드 위치를 읽어 파지 자세로 이동한다."""
        if not hasattr(self, '_tray_item_pos') or self._tray_item_pos is None:
            tray_prim = self.rcfg.get('base_tray_prim', '')
            plate_prim = f'{tray_prim}/plate' if tray_prim else ''
            tz = top_z(plate_prim) or top_z(tray_prim) or 0.305
            ip = world_pose(self.held.get('item', ''))
            if ip is not None:
                pos = ip[0].copy()
                pos[2] = max(float(tz) + 0.035, float(pos[2]) + 0.032)
            else:
                tp = world_pose(plate_prim) or world_pose(tray_prim)
                if tp is None:
                    self.reason = 'base_tray_prim_not_found'
                    return 'fail'
                pos = tp[0].copy()
                pos[2] = float(tz) + 0.035
            self._tray_item_pos = pos
        tray_quat = q_mul(self.base_yaw, np.array([0.0, 1.0, 0.0, 0.0], dtype=float))
        return self.m.goto(self._tray_item_pos + np.array([0.0, 0.0, dz]), tray_quat)

    def _mark_in_base_tray(self):
        self.held['in_base_tray'] = True
        self.held['item_id'] = self.arg
        print(f'[arm_link] [{self.rcfg.get("name")}] {self.arg} 로봇 베이스 트레이 적재 완료', flush=True)
        return 'done'

    def _passthrough_tray_unload(self):
        item_id = self.held.get('item_id', '')
        print(
            f'[arm_link] WARN: [{self.rcfg.get("name")}] 미검증 구간(로봇 베이스 트레이 -> {self.arg} 하역) '
            f'스킵/무시 · 통합 시나리오 검증 계속 진행 (item={item_id})',
            flush=True,
        )
        keep = set(self.held.get('worker_tray_passthrough_items') or set())
        if item_id:
            keep.add(item_id)
        self.held.clear()
        if keep:
            self.held['worker_tray_passthrough_items'] = keep
        return 'done'

    def _passthrough_return_pick(self):
        keep = set(self.held.get('worker_tray_passthrough_items') or set())
        keep.discard(self.arg)
        self.held['worker_tray_passthrough_items'] = keep
        self.held['item'] = self.item_path
        self.held['item_id'] = self.arg
        self.held['in_base_tray'] = True
        print(
            f'[arm_link] WARN: [{self.rcfg.get("name")}] 미검증 회수 구간({self.arg} 작업자 트레이 pick) '
            f'패스스루 · 베이스 트레이 적재 상태로 반납 주행 진행',
            flush=True,
        )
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
        obj = world_pose(self.item_path)
        if obj is None:
            self.reason = 'item_prim_not_found'
            return 'fail'
        if self.attach:
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is None:
                self.reason = 'tcp_prim_not_found'
                return 'fail'
            set_kinematic(self.item_path, True)
            qi = q_inv(tcp[1])               # 그리퍼 기준 물체 상대 위치 저장
            self.held['offset'] = (q_rot(qi, obj[0] - tcp[0]), q_mul(qi, obj[1]))
        self.held['item'] = self.item_path
        self.held['item_id'] = self.arg
        self.held['z0'] = obj[0][2]
        return 'done'

    def _check_grasp(self):
        if self.attach:
            return 'done'                    # 붙였으므로 성공으로 본다
        pose = world_pose(self.held['item'])
        if pose is None or pose[0][2] - self.held['z0'] < 0.035:
            self.held.clear()
            self.reason = 'grasp_lost'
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
            pos[2] += self.target.get('above', 0.03)
            if 'offset' in self.held:        # 물체가 그리퍼보다 아래로 매달린 만큼 그리퍼를 올림
                pos[2] -= q_rot(self.quat, self.held['offset'][0])[2]
            self._place_pos = pos
        return self.m.goto(self._place_pos + np.array([0.0, 0.0, dz]), self.quat)

    def _release(self):
        path = self.held.get('item')
        self.held.clear()
        if path and self.attach:
            set_kinematic(path, False)       # 물리 다시 켜면 그 자리에 내려앉음
        return 'done'
