"""Isaac 쪽 장비 명령 수신 · 실행 (PC A · isaac_python 전용) · 리프트 1 · 2 · 차량

표준 메시지(std_msgs/String)만 쓴다. repair_interfaces import 금지.
반드시 enable_extension('isaacsim.ros2.bridge') + simulation_app.update() 이후에 import 한다.

약속 (docs/EQUIPMENT.md · ROS 쪽은 facility/repair_equipment/equipment_bridge_server.py)
  구독 /<장비>/equip_cmd    : "<id> <operation> [target]"  |  "<id> stop"
  발행 /<장비>/equip_result : "<id> ok"  |  "<id> fail <이유>"  |  "<id> phase <진행>"

구성
  EquipmentLink   : ROS 토픽 받기 · 결과 보내기 (arm_link.ArmLink 와 같은 구조)
  EquipmentRunner : 명령 1개씩 실행 · stop 처리 · 매 프레임 step()
  LiftMotion      : 리프트 프리즘 조인트 drive 목표 높이 → PhysX 조인트 위치와 안정화로 완료 판정 (상엽 carlift_test.py 방식)
  spawn_equipment : Play 전에 리프트를 Station 자리에 불러옴 (lift_setup.py)
  VehicleMotion  : 입출고 경로 추종 · 가감속 · 동적 Sonata 생성/제거

sim_config.yaml 예
  equipment:
    lift_1: {kind: lift, spawn: {station: /World/Station1, car: true, car_placeholder: /World/Car1}}
    lift_2: {kind: lift, spawn: {station: /World/Station2}}
    # 이미 장면에 있는 리프트면 spawn 대신 joint · carriage 경로를 직접
    # lift_1: {kind: lift, joint: /World/car_lift/car_lift/LiftPrismaticJoint, carriage: /World/car_lift/car_lift/car_lift_carriage}
"""
import json
import math
import os
import time
import traceback

import rclpy
from std_msgs.msg import String

from shop_config import asset_path, load_common, names, size_m

EQUIP_CMD = 'equip_cmd'          # repair_common/names.py 와 같은 값 (Isaac 은 import 못 해서 복사)
EQUIP_RESULT = 'equip_result'


class EquipmentLink:
    def __init__(self, eid: str):
        if not rclpy.ok():
            rclpy.init()
        self.eid = eid
        self.node = rclpy.create_node(f'isaac_equipment_link_{eid}')
        self.pub = self.node.create_publisher(String, f'/{eid}/{EQUIP_RESULT}', 10)
        self.node.create_subscription(String, f'/{eid}/{EQUIP_CMD}', self._on_cmd, 10)
        self._queue = []
        self._stops = set()
        self._seen = set()
        print(f'[equipment_link] /{eid}/{EQUIP_CMD} 대기')

    def _on_cmd(self, msg: String):
        parts = msg.data.strip().split()
        if len(parts) < 2:
            print(f'[equipment_link] 형식 오류 무시: "{msg.data}"')
            return
        cid, op, target = parts[0], parts[1], (parts[2] if len(parts) > 2 else '')
        if op == 'stop':
            self._stops.add(cid)
            return
        if cid in self._seen:
            return
        self._seen.add(cid)
        self._queue.append((cid, op, target))
        print(f'[equipment_link] ← {cid} {op} {target}')

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def take(self):
        return self._queue.pop(0) if self._queue else None

    def stop_requested(self, cid: str) -> bool:
        return cid in self._stops

    def phase(self, cid: str, text: str):
        self.pub.publish(String(data=f'{cid} phase {text}'))

    def reply(self, cid: str, ok: bool, reason: str = ''):
        text = f'{cid} ok' if ok else f'{cid} fail {reason or "unknown"}'
        self.pub.publish(String(data=text))
        print(f'[equipment_link] → {text}')

    def close(self):
        self.node.destroy_node()


class LiftMotion:
    """리프트 1대. start(op, target) 후 매 프레임 step() → 'running' | 'done' | 'fail:<이유>'."""

    TOL = 0.01
    SPEED_TOL = 0.01
    TRAVEL_SPEED = 0.18
    SETTLE_TIME = 0.2
    TIMEOUT = 60.0

    def __init__(self, cfg: dict):
        self.joint_path = cfg['joint']
        self.carriage = cfg['carriage']
        self.heights = dict(cfg.get('heights') or {'lowered': 0.0, 'raised': 0.45})
        self.travel_speed = float(cfg.get('travel_speed', self.TRAVEL_SPEED))
        self.joint = None
        self.stopping = False

    def _bind_joint(self):
        import omni.usd
        from lift_setup import LiftJoint

        return LiftJoint(omni.usd.get_context().get_stage(), self.joint_path, self.carriage)

    def _position(self):
        position = self.joint.position()
        if not math.isfinite(position):
            raise RuntimeError(f'{self.joint_path}: invalid PhysX joint position {position}')
        return position

    def _set_goal(self, goal, position, sim_time):
        self.target = min(self.joint.upper, max(self.joint.lower, position))
        self.joint.set_target(self.target)
        self.goal = goal
        self.last_position = position
        self.last_sim_time = sim_time
        self.stable_since = None
        self.deadline = time.monotonic() + self.TIMEOUT

    def _failure(self, reason, detail):
        print(f'[lift] {self.joint_path} {reason}: {detail}', flush=True)
        return f'fail:{reason}'

    def start(self, op, target, sim_time):
        key = {'raise': 'raised', 'lower': 'lowered'}.get(op)
        if key is None:
            return f'fail:unknown_op_{op}'
        if sim_time is None:
            return 'fail:physics_not_playing'
        self.stopping = False
        try:
            self.joint = self._bind_joint()
            goal = float(self.heights[key])
            if not math.isfinite(goal) or not self.joint.lower - 1e-6 <= goal <= self.joint.upper + 1e-6:
                return self._failure('target_out_of_limits', goal)
            self._set_goal(goal, self._position(), sim_time)
        except (ValueError, RuntimeError, TypeError, KeyError) as exc:
            return self._failure('physics_unavailable', exc)
        return 'running'

    def step(self, sim_time):
        if time.monotonic() >= self.deadline:
            return self._failure('timeout', f'last q={self.last_position:.4f} target={self.goal:.4f}')
        if sim_time is None:
            return 'running'
        elapsed = sim_time - self.last_sim_time
        if elapsed < 0:
            return self._failure('physics_reset', f'sim time {self.last_sim_time:.3f} -> {sim_time:.3f}')
        if elapsed == 0:
            return 'running'
        try:
            position = self._position()
            if self.target != self.goal:
                remaining = self.goal - self.target
                travel = self.travel_speed * elapsed
                self.target = self.goal if abs(remaining) <= travel else self.target + math.copysign(travel, remaining)
                self.joint.set_target(self.target)
        except RuntimeError as exc:
            return self._failure('physics_unavailable', exc)
        velocity = (position - self.last_position) / elapsed
        self.last_position = position
        self.last_sim_time = sim_time
        if self.target != self.goal or abs(position - self.goal) >= self.TOL or abs(velocity) >= self.SPEED_TOL:
            self.stable_since = None
            return 'running'
        if self.stable_since is None:
            self.stable_since = sim_time
        if sim_time - self.stable_since < self.SETTLE_TIME:
            return 'running'
        print(f'[lift] {self.joint_path} settled q={position:.4f} target={self.goal:.4f} qd={velocity:.4f}',
              flush=True)
        return 'fail:stopped' if self.stopping else 'done'

    def stop(self, sim_time):
        if sim_time is None:
            return 'running'
        try:
            position = self._position()
            self._set_goal(min(self.joint.upper, max(self.joint.lower, position)), position, sim_time)
        except RuntimeError as exc:
            return self._failure('stop_failed', exc)
        self.stopping = True
        return 'running'


def _angle_delta(a, b):
    return (b - a + math.pi) % (2.0 * math.pi) - math.pi


def _quarter_arc(start, end, center, clockwise, spacing=0.25, center_bias_x=0.0):
    """Sample a circular or elliptical quarter turn between authored waypoints."""
    radius_x = abs(end[0] - center[0])
    radius_y = abs(start[1] - center[1])
    if radius_x < 1e-3 or radius_y < 1e-3:
        raise ValueError(f'invalid vehicle turn radii rx={radius_x:.3f}, ry={radius_y:.3f} m')
    a0 = math.atan2(start[1] - center[1], start[0] - center[0])
    a1 = math.atan2(end[1] - center[1], end[0] - center[0])
    sweep = _angle_delta(a0, a1)
    if clockwise and sweep > 0:
        sweep -= 2.0 * math.pi
    elif not clockwise and sweep < 0:
        sweep += 2.0 * math.pi
    if abs(abs(sweep) - math.pi / 2.0) > 0.03:
        raise ValueError(f'vehicle route requires a quarter turn, got {math.degrees(sweep):.1f} deg')
    count = max(2, math.ceil(max(radius_x, radius_y) * abs(sweep) / spacing))
    points = []
    for i in range(count + 1):
        u = i / count
        angle = a0 + sweep * u
        bias = center_bias_x * math.sin(math.pi * u) ** 2
        points.append((center[0] + radius_x * math.cos(angle) - bias,
                       center[1] + radius_y * math.sin(angle)))
    return points


class VehicleMotion:
    """Dynamic Sonata following sampled, collision-aware world-space routes."""

    ROUTE_OWNER = None

    def __init__(self, cfg):
        self.config = dict(cfg)
        self.prim_path = cfg['prim']
        self.asset_path = str(asset_path(cfg['asset']))
        self.route_root = cfg['route_root']
        self.route_cfg = cfg['lifts']
        self.wheelbase = float(cfg.get('wheelbase_m', 2.84))
        self.max_speed = float(cfg.get('max_speed_mps', 0.8))
        self.active_max_speed = self.max_speed
        self.turn_speed = float(cfg.get('turn_speed_mps', 0.8))
        self.turn_approach_distance = float(cfg.get('turn_approach_distance_m', 2.0))
        self.turn_exit_distance = float(cfg.get('turn_exit_distance_m', 1.0))
        self.acceleration = float(cfg.get('acceleration_mps2', 0.35))
        self.deceleration = float(cfg.get('deceleration_mps2', 0.55))
        self.max_steer = float(cfg.get('max_steer_rad', 0.52))
        self.lookahead = float(cfg.get('lookahead_m', 1.4))
        self.terminal_lookahead_min = float(cfg.get('terminal_lookahead_min_m', 0.5))
        self.terminal_approach_distance = float(cfg.get('terminal_approach_distance_m', 4.0))
        self.terminal_approach_speed = float(cfg.get('terminal_approach_speed_mps', 0.35))
        self.stop_tolerance = float(cfg.get('stop_tolerance_m', 0.08))
        self.settle_time = float(cfg.get('settle_time_s', 0.3))
        self.timeout_s = float(load_common('equipment.yaml')['vehicle_execution_timeout_s'])
        if self.wheelbase <= 0 or self.max_speed <= 0 or self.acceleration <= 0 or self.deceleration <= 0:
            raise ValueError('vehicle wheelbase, speed and acceleration must be positive')
        self.stage = None
        self.prim = None
        self.body = None
        self.parked_checked = False
        self.filtered_body = ''
        self.pad_filter_restore = {}
        self.route = []
        self.cumulative = []
        self.path_index = 0
        self.progress_s = 0.0
        self.phase_index = 0
        self.phases = []
        self.operation = ''
        self.target = ''
        self.speed = 0.0
        self.gear = 1
        self.stopping = False
        self.stable_since = None
        self.deadline = 0.0
        self.last_sim_time = None
        self.last_debug_time = None
        self.stall_since = None
        self.contact_report = None
        self.goal_xy = (0.0, 0.0)
        self.goal_yaw = 0.0
        self.entry_route_length = 0.0
        self.turn_route_s = 0.0
        self.prelift_route_s = 0.0
        self.turn_speed_window = None
        self.position = cfg.get('start', 'outside')
        self.current_lift = self.position if self.position in self.route_cfg else ''

    def _bind_stage(self):
        import omni.usd
        self.stage = omni.usd.get_context().get_stage()

    def _prim_xy(self, path):
        from pxr import Usd, UsdGeom
        prim = self.stage.GetPrimAtPath(path)
        if not prim:
            raise ValueError(f'missing route prim {path}')
        p = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        return float(p[0]), float(p[1])

    def _lift_points(self, lift):
        from pxr import Usd, UsdGeom
        cfg = self.route_cfg.get(lift)
        if not cfg:
            raise ValueError(f'unsupported lift {lift}')
        point = lambda name: self._prim_xy(f'{self.route_root}/{name}')
        turn, prelift = point(cfg['turn']), point(cfg['prelift'])
        dock = self._prim_xy(cfg['dock'])
        route_offset_x = float(cfg.get('path_center_offset_x_m', 0.0))
        prelift = (prelift[0] + route_offset_x, prelift[1])
        dock = (dock[0] + route_offset_x + float(cfg.get('dock_offset_x_m', 0.0)),
                dock[1] + float(cfg.get('dock_offset_y_m', 0.04)))
        entry_arc = _quarter_arc(turn, prelift, (turn[0], prelift[1]), clockwise=True,
                                 center_bias_x=0.15)
        outside, entrance, inside = point('Outside'), point('Entrance'), point('Inside')
        entry = [outside, entrance, inside, turn] + entry_arc[1:] + [dock]
        route_s = [0.0]
        for a, b in zip(entry, entry[1:]):
            route_s.append(route_s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        turn_index = min(range(len(entry)), key=lambda i: math.dist(entry[i], turn))
        prelift_index = min(range(len(entry)), key=lambda i: math.dist(entry[i], prelift))
        self.entry_route_length = route_s[-1]
        self.turn_route_s = route_s[turn_index]
        self.prelift_route_s = route_s[prelift_index]

        # Exit by retracing the complete entry route in forward gear. Split at
        # Inside so pad contacts are restored after clearing the lift bay.
        self.exit_forward_path = list(reversed(entry))
        exit_extension = float(cfg.get('exit_extension_m', 0.0))
        if exit_extension < 0.0:
            raise ValueError(f'{lift} exit_extension_m must be nonnegative')
        if exit_extension > 0.0:
            self.exit_forward_path.append((outside[0] + exit_extension, outside[1]))
        self.exit_split_index = self.exit_forward_path.index(inside)
        entrance_x = point('Entrance')[0]
        exit_path = self.exit_forward_path

        # Reverse entry means the Sonata body faces -Y on the lift and +X outside.
        self.filtered_body = cfg['fixed_body']
        self.goal_xy = dock
        self.goal_yaw = math.radians(float(cfg.get('dock_yaw_deg', 270.0)))
        outside_yaw = math.radians(float(self.config.get('outside_yaw_deg', 0.0)))
        self.outside_xy = (outside[0] + exit_extension, outside[1])
        self.outside_yaw = outside_yaw
        self.entrance_x = entrance_x
        return entry, exit_path

    def _spawn(self, xy, yaw=None):
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
        existing = self.stage.GetPrimAtPath(self.prim_path)
        if existing:
            raise RuntimeError(f'vehicle prim already exists: {self.prim_path}')
        if not os.path.isfile(self.asset_path):
            raise FileNotFoundError(self.asset_path)
        try:
            UsdGeom.Xform.Define(self.stage, Sdf.Path(self.prim_path.rsplit('/', 1)[0]))
            xf = UsdGeom.Xform.Define(self.stage, self.prim_path)
            root = xf.GetPrim()
            root.GetReferences().AddReference(self.asset_path, '/Sonata')
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], 0.008))
            xf.AddRotateZOp().Set(math.degrees(self.outside_yaw if yaw is None else yaw))
            if not root.GetChildren():
                raise RuntimeError(f'Sonata asset did not compose at {self.prim_path}')
            rolling_mat = UsdShade.Material.Define(self.stage, f'{self.prim_path}/_RollingMat')
            rm_api = UsdPhysics.MaterialAPI.Apply(rolling_mat.GetPrim())
            rm_api.CreateStaticFrictionAttr().Set(0.02)
            rm_api.CreateDynamicFrictionAttr().Set(0.02)
            rm_api.CreateRestitutionAttr().Set(0.0)
            PhysxSchema.PhysxMaterialAPI.Apply(rolling_mat.GetPrim()).CreateFrictionCombineModeAttr().Set('min')
            for part in Usd.PrimRange(root):
                if part != root and part.HasAPI(UsdPhysics.RigidBodyAPI):
                    part.RemoveAPI(UsdPhysics.RigidBodyAPI)
                    part.RemoveAPI(UsdPhysics.MassAPI)
                if part != root and part.HasAPI(UsdPhysics.CollisionAPI):
                    if part.IsA(UsdGeom.Mesh):
                        UsdPhysics.MeshCollisionAPI.Apply(part).CreateApproximationAttr().Set('convexHull')
                    UsdShade.MaterialBindingAPI.Apply(part).Bind(
                        rolling_mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
            rb = UsdPhysics.RigidBodyAPI.Apply(root)
            rb.CreateKinematicEnabledAttr().Set(False)
            rb.CreateVelocityAttr().Set(Gf.Vec3f(0.0))
            rb.CreateAngularVelocityAttr().Set(Gf.Vec3f(0.0))
            UsdPhysics.MassAPI.Apply(root).CreateMassAttr().Set(1500.0)
            PhysxSchema.PhysxRigidBodyAPI.Apply(root).CreateEnableCCDAttr().Set(True)
            if self.config.get('contact_diagnostics', True):
                PhysxSchema.PhysxContactReportAPI.Apply(root).CreateThresholdAttr().Set(0.0)
                try:
                    from isaacsim.sensors.physics import _sensor
                    self.contact_report = _sensor.acquire_contact_sensor_interface()
                except Exception as exc:
                    print(f'[vehicle] contact diagnostic unavailable: {exc}', flush=True)
            self.prim, self.body = root, rb
        except Exception:
            self.stage.RemovePrim(self.prim_path)
            raise

    def park_if_started_on_lift(self, sim_time):
        """Spawn the vehicle docked on its start lift, in the state a finished entry leaves it.

        Runs once, on the first playing step, when the configured start position is a lift.
        """
        if self.parked_checked or sim_time is None:
            return
        self.parked_checked = True
        lift = self.current_lift
        if not lift or self.prim:
            return
        try:
            self._bind_stage()
            self._lift_points(lift)                       # sets the dock pose and the lift body to filter
            self._spawn(self.goal_xy, self.goal_yaw)
            self._set_lift_filter(True)
            self._enable_pad_contact()
            self.target = lift
            print(f'[vehicle] {self.prim_path} parked on {lift} at start '
                  f'xy=({self.goal_xy[0]:.3f},{self.goal_xy[1]:.3f}) yaw={math.degrees(self.goal_yaw):.1f}deg', flush=True)
        except Exception as exc:
            print(f'[vehicle] {self.prim_path} could not start parked on {lift}: {type(exc).__name__}: {exc}\n'
                  f'{traceback.format_exc()}', flush=True)
            self._destroy_vehicle()
            self.position, self.current_lift = 'outside', ''

    def _set_lift_filter(self, enabled):
        from pxr import Sdf, UsdPhysics
        if not self.prim or not self.filtered_body:
            return
        api = UsdPhysics.FilteredPairsAPI(self.prim)
        if enabled:
            api = UsdPhysics.FilteredPairsAPI.Apply(self.prim)
            api.CreateFilteredPairsRel().AddTarget(Sdf.Path(self.filtered_body))
        elif api:
            rel = api.GetFilteredPairsRel()
            rel.SetTargets([p for p in rel.GetTargets() if str(p) != self.filtered_body])

    def _enable_pad_contact(self):
        from pxr import Sdf, UsdPhysics
        from lift_setup import _configure_vehicle_contact
        base = Sdf.Path(self.filtered_body).GetParentPath()
        carriage = self.stage.GetPrimAtPath(base.AppendChild('car_lift_carriage'))
        pads = [p for p in carriage.GetChildren() if p.GetName().startswith('LiftPad')]
        if len(pads) != 4:
            raise RuntimeError(f'{carriage.GetPath()}: expected four lift pads')
        self.pad_filter_restore = {}
        for pad in pads:
            api = UsdPhysics.FilteredPairsAPI(pad)
            rel = api.GetFilteredPairsRel() if api else None
            self.pad_filter_restore[str(pad.GetPath())] = rel.GetTargets() if rel else []
        _configure_vehicle_contact(self.stage, self.prim, base)

    def _restore_pad_contact(self):
        from pxr import Sdf, UsdPhysics
        for path, targets in self.pad_filter_restore.items():
            prim = self.stage.GetPrimAtPath(path)
            if prim:
                UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets(targets)
        proxy = self.stage.GetPrimAtPath(f'{self.prim_path}/LiftUndersideCollider')
        if proxy:
            self.stage.RemovePrim(proxy.GetPath())
        self.pad_filter_restore = {}

    def _smooth_points(self, points, gear, end_yaw):
        clean = [points[0]]
        for p in points[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-4:
                clean.append(p)
        self.phases.append((clean, gear, end_yaw))

    def start(self, op, target, sim_time):
        if sim_time is None:
            return 'fail:physics_not_playing'
        if op not in ('enter', 'exit'):
            return f'fail:unknown_op_{op}'
        if op == 'enter' and target not in self.route_cfg:
            return f'fail:unknown_lift_{target}'
        if op == 'exit' and target not in ('parking_1', 'parking_2'):
            return f'fail:unknown_parking_{target}'
        if self.ROUTE_OWNER and self.ROUTE_OWNER != self.prim_path:
            return 'fail:vehicle_route_busy'
        spawned = False
        try:
            self._bind_stage()
            if op == 'enter':
                if self.prim:
                    return 'fail:vehicle_already_active'
                lift = target
                self.active_max_speed = float(self.route_cfg[lift].get('max_speed_mps', self.max_speed))
                entry, _ = self._lift_points(lift)
                self._spawn(entry[0])
                spawned = True
                self._set_lift_filter(True)
                self.phases = []
                self._smooth_points(entry, -1, self.goal_yaw)
                self.target = lift
            else:
                if not self.prim or not self.prim.IsValid():
                    return 'fail:vehicle_not_active'
                lift = self.current_lift
                if lift not in self.route_cfg:
                    return 'fail:vehicle_not_on_lift'
                self.active_max_speed = float(self.route_cfg[lift].get('max_speed_mps', self.max_speed))
                self.target = target
                entry, exit_path = self._lift_points(lift)
                self.phases = []
                split = self.exit_split_index
                self._smooth_points(exit_path[:split + 1], 1, self.outside_yaw)
                self._smooth_points(exit_path[split:], 1, self.outside_yaw)
                self.goal_xy = self.outside_xy
                self.goal_yaw = self.outside_yaw
            self.operation = op
            self.phase_index = 0
            self.speed = 0.0
            self.path_index = 0
            self.stopping = False
            self.stable_since = None
            self.last_sim_time = sim_time
            self.last_debug_time = sim_time
            self.deadline = time.monotonic() + self.timeout_s
            self._activate_phase()
            type(self).ROUTE_OWNER = self.prim_path
            print(f'[vehicle] {self.prim_path} {op} {target} · start={self.route[0]} goal={self.route[-1]}',
                  flush=True)
        except Exception as exc:
            print(f'[vehicle] {self.prim_path} start failed: {type(exc).__name__}: {exc}\n'
                  f'{traceback.format_exc()}', flush=True)
            if spawned:
                self._restore_pad_contact()
                self._destroy_vehicle()
            self._release_route()
            return f'fail:vehicle_setup_{type(exc).__name__}'
        return 'running'

    def _activate_phase(self):
        points, self.gear, _ = self.phases[self.phase_index]
        self.route = points
        self.cumulative = [0.0]
        for a, b in zip(points, points[1:]):
            self.cumulative.append(self.cumulative[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.path_index = 0
        self.progress_s = 0.0
        self.turn_speed_window = None
        if self.operation == 'enter' and self.phase_index == 0:
            self.turn_speed_window = (
                max(0.0, self.turn_route_s - self.turn_approach_distance),
                min(self.cumulative[-1], self.prelift_route_s + self.turn_exit_distance),
            )
        elif self.operation == 'exit' and self.phase_index == 0:
            turn_end = self.entry_route_length - self.turn_route_s + self.turn_exit_distance
            self.turn_speed_window = (0.0, min(self.cumulative[-1], turn_end))

    def _pose(self):
        from pxr import Gf, Usd, UsdGeom
        if not self.prim or not self.prim.IsValid():
            raise RuntimeError('vehicle rigid body is no longer valid')
        xf = UsdGeom.Xformable(self.prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        pos = xf.ExtractTranslation()
        q = xf.ExtractRotationQuat()
        v = q.GetImaginary()
        yaw = math.atan2(2.0 * (q.GetReal() * v[2] + v[0] * v[1]),
                         1.0 - 2.0 * (v[1] * v[1] + v[2] * v[2]))
        return (float(pos[0]), float(pos[1])), yaw

    def _target_point(self, pos, lookahead=None):
        segment = self.path_index
        progress = self.progress_s
        best = float('inf')
        end = min(len(self.route) - 1, self.path_index + 16)
        for i in range(max(0, self.path_index - 2), end):
            a, b = self.route[i], self.route[i + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            span2 = dx * dx + dy * dy
            t = 0.0 if span2 < 1e-9 else max(0.0, min(1.0,
                ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / span2))
            qx, qy = a[0] + t * dx, a[1] + t * dy
            d = math.hypot(qx - pos[0], qy - pos[1])
            projected_s = self.cumulative[i] + t * math.sqrt(span2)
            if projected_s >= self.progress_s - 0.1 and d < best:
                best, segment, progress = d, i, projected_s
        self.path_index = max(self.path_index, segment)
        self.progress_s = max(self.progress_s, progress)
        target_s = self.progress_s + (self.lookahead if lookahead is None else lookahead)
        for i in range(self.path_index + 1, len(self.cumulative)):
            if self.cumulative[i] >= target_s:
                before, after = self.route[i - 1], self.route[i]
                span = self.cumulative[i] - self.cumulative[i - 1]
                t = 1.0 if span < 1e-6 else (target_s - self.cumulative[i - 1]) / span
                return before[0] + (after[0] - before[0]) * t, before[1] + (after[1] - before[1]) * t
        return self.route[-1]

    def _write_velocity(self, speed, yaw_rate):
        from pxr import Gf
        _, yaw = self._pose()
        current = self.body.GetVelocityAttr().Get()
        current = current if current is not None else Gf.Vec3f(0.0)
        self.body.GetVelocityAttr().Set(Gf.Vec3f(self.gear * speed * math.cos(yaw),
                                                self.gear * speed * math.sin(yaw), current[2]))
        angular = self.body.GetAngularVelocityAttr().Get()
        angular = angular if angular is not None else Gf.Vec3f(0.0)
        self.body.GetAngularVelocityAttr().Set(Gf.Vec3f(angular[0], angular[1], math.degrees(yaw_rate)))

    def step(self, sim_time):
        if not self.prim:
            return 'fail:vehicle_not_active'
        if time.monotonic() >= self.deadline:
            self._write_velocity(0.0, 0.0)
            self._release_route()
            return 'fail:timeout'
        if sim_time is None:
            return 'running'
        elapsed = sim_time - self.last_sim_time
        if elapsed <= 0.0:
            return 'running'
        self.last_sim_time = sim_time
        try:
            pos, yaw = self._pose()
            goal = self.route[-1]
            dist_to_goal = math.hypot(goal[0] - pos[0], goal[1] - pos[1])
            velocity = self.body.GetVelocityAttr().Get()
            actual_speed = math.hypot(float(velocity[0]), float(velocity[1])) if velocity else 0.0
            if not self.stopping and self.speed >= 0.3 and actual_speed < 0.08:
                if self.stall_since is None:
                    self.stall_since = sim_time
                elif sim_time - self.stall_since >= 1.0:
                    self._log_stall_contacts(pos)
                    self.stall_since = sim_time
            else:
                self.stall_since = None
            if self.last_debug_time is None or sim_time - self.last_debug_time >= 5.0:
                angular = self.body.GetAngularVelocityAttr().Get()
                print(f'[vehicle] diag op={self.operation} phase={self.phase_index} '
                      f'gear={self.gear:+d} xy=({pos[0]:.3f},{pos[1]:.3f}) '
                      f'yaw={math.degrees(yaw):.1f} speed_cmd={self.speed:.3f} '
                      f'vel=({velocity[0]:.3f},{velocity[1]:.3f},{velocity[2]:.3f}) '
                      f'ang_z={angular[2]:.2f} dist={dist_to_goal:.3f} '
                      f'progress={self.progress_s:.3f}/{self.cumulative[-1]:.3f}', flush=True)
                self.last_debug_time = sim_time
            if not self.stopping and dist_to_goal <= self.stop_tolerance and self.speed <= 0.06:
                self.speed = 0.0
                self._write_velocity(0.0, 0.0)
                _, _, phase_yaw = self.phases[self.phase_index]
                if self.phase_index + 1 < len(self.phases):
                    if self.operation == 'exit' and self.phase_index == 0:
                        self._restore_pad_contact()
                    self.phase_index += 1
                    self._activate_phase()
                    self.speed = 0.0
                    return 'running'
                if abs(_angle_delta(yaw, phase_yaw)) > 0.10:
                    self._release_route()
                    return 'fail:heading_alignment'
                if self.stable_since is None:
                    self.stable_since = sim_time
                if sim_time - self.stable_since < self.settle_time:
                    return 'running'
                if self.operation == 'exit':
                    if pos[0] < self.entrance_x + 2.6:
                        self._release_route()
                        return 'fail:exit_not_clear'
                    self._set_lift_filter(False)
                    self._destroy_vehicle()
                    self.position = self.target
                    self.current_lift = ''
                elif self.operation == 'enter':
                    self._enable_pad_contact()
                    self.position = self.target
                    self.current_lift = self.target
                self._release_route()
                print(f'[vehicle] {self.prim_path} {self.operation} complete '
                      f'xy=({pos[0]:.3f},{pos[1]:.3f}) yaw={math.degrees(yaw):.2f}deg', flush=True)
                return 'done'

            if self.stopping:
                self.speed = max(0.0, self.speed - self.deceleration * elapsed)
                if self.speed <= 0.04:
                    self.speed = 0.0
                    self._write_velocity(0.0, 0.0)
                    if self.stable_since is None:
                        self.stable_since = sim_time
                    if sim_time - self.stable_since >= self.settle_time:
                        print(f'[vehicle] {self.prim_path} stopped '
                              f'xy=({pos[0]:.3f},{pos[1]:.3f}) yaw={math.degrees(yaw):.2f}deg', flush=True)
                        self._release_route()
                        return 'fail:stopped'
                    return 'running'
                self.stable_since = None
            else:
                self.stable_since = None

            remaining = max(0.0, self.cumulative[-1] - self.progress_s)
            if self.terminal_approach_distance > 0.0:
                terminal_fraction = min(1.0, remaining / self.terminal_approach_distance)
                reduced_lookahead = self.terminal_lookahead_min + (
                    self.lookahead - self.terminal_lookahead_min
                ) * terminal_fraction
                effective_lookahead = min(self.lookahead, reduced_lookahead)
            else:
                effective_lookahead = self.lookahead
            target = self._target_point(pos, effective_lookahead)
            max_curvature = math.tan(self.max_steer) / self.wheelbase
            _, _, phase_yaw = self.phases[self.phase_index]
            if self.phase_index + 1 == len(self.phases) and remaining <= self.terminal_lookahead_min:
                heading_err = _angle_delta(yaw, phase_yaw)
                max_yaw_rate = abs(self.speed) * max_curvature
                yaw_rate = max(-max_yaw_rate, min(max_yaw_rate, 2.0 * heading_err)) if self.speed > 0.02 else 0.0
            else:
                # Reverse travel points 180 degrees from the body heading. Wrap the
                # absolute heading; _angle_delta(a, b) would instead return only
                # the relative 180-degree difference (always -pi).
                travel_yaw = yaw if self.gear > 0 else yaw + math.pi
                bearing = math.atan2(target[1] - pos[1], target[0] - pos[0])
                alpha = _angle_delta(travel_yaw, bearing)
                look = max(effective_lookahead,
                           math.hypot(target[0] - pos[0], target[1] - pos[1]))
                curvature = 2.0 * math.sin(alpha) / look
                curvature = max(-max_curvature, min(max_curvature, curvature))
                steering = math.atan(self.wheelbase * curvature) * self.gear
                yaw_rate = self.gear * self.speed / self.wheelbase * math.tan(steering)

            if dist_to_goal <= self.stop_tolerance * 0.5 or remaining <= 0.01:
                desired = 0.0
            else:
                desired = min(self.active_max_speed, math.sqrt(2.0 * self.deceleration * remaining))
            if (self.turn_speed_window is not None
                    and self.turn_speed_window[0] <= self.progress_s <= self.turn_speed_window[1]):
                desired = min(desired, self.turn_speed)
            if (self.operation == 'enter' and self.terminal_approach_distance > 0.0
                    and remaining <= self.terminal_approach_distance):
                desired = min(desired, self.terminal_approach_speed)
            if self.stopping:
                desired = 0.0
            delta = (self.acceleration if desired > self.speed else self.deceleration) * elapsed
            self.speed += math.copysign(min(abs(desired - self.speed), delta), desired - self.speed)
            self._write_velocity(self.speed, yaw_rate)
        except Exception as exc:
            print(f'[vehicle] {self.prim_path} step failed: {type(exc).__name__}: {exc}\n'
                  f'{traceback.format_exc()}', flush=True)
            try:
                self._write_velocity(0.0, 0.0)
            except Exception:
                pass
            self._release_route()
            return 'fail:physics_unavailable'
        return 'running'

    def _log_stall_contacts(self, pos):
        if self.contact_report is None:
            print(f'[vehicle] stall op={self.operation} xy=({pos[0]:.3f},{pos[1]:.3f}) '
                  'contact report unavailable', flush=True)
            return
        try:
            raw = self.contact_report.get_rigid_body_raw_data(self.prim_path)
            if raw is None:
                raw = ()
            pairs = set()
            for contact in raw:
                a = self.contact_report.decode_body_name(contact['body0'])
                b = self.contact_report.decode_body_name(contact['body1'])
                if a != self.prim_path:
                    pairs.add(a)
                if b != self.prim_path:
                    pairs.add(b)
            print(f'[vehicle] stall op={self.operation} xy=({pos[0]:.3f},{pos[1]:.3f}) '
                  f'contacts={sorted(pairs) if pairs else "none"}', flush=True)
        except Exception as exc:
            print(f'[vehicle] stall contact query failed: {type(exc).__name__}: {exc}', flush=True)

    def stop(self, sim_time):
        if sim_time is None:
            return 'running'
        self.stopping = True
        self.stable_since = None
        return 'running'

    def _destroy_vehicle(self):
        if self.stage and self.prim:
            self.stage.RemovePrim(self.prim.GetPath())
        self.prim = None
        self.body = None

    def _release_route(self):
        if type(self).ROUTE_OWNER == self.prim_path:
            type(self).ROUTE_OWNER = None


MOTIONS = {'lift': LiftMotion, 'vehicle': VehicleMotion}


def spawn_equipment(cfg_equipment: dict):
    """Play 전에 부른다. spawn 이 있는 장비를 장면에 불러오고 joint · carriage 경로를 채운다.
    실패해도 로봇 쪽은 돌아가야 하므로 그 장비만 끄고 계속한다. 반환: 쓸 수 있는 장비 설정 dict."""
    import omni.usd
    from lift_setup import configure_vehicle_entry_ground, spawn_lift
    stage = omni.usd.get_context().get_stage()
    if any((ec or {}).get('kind') == 'vehicle' and (ec or {}).get('enabled', True)
           for ec in (cfg_equipment or {}).values()):
        configure_vehicle_entry_ground(stage)
    ok = {}
    for eid, ec in (cfg_equipment or {}).items():
        ec = dict(ec or {})
        if ec.get('enabled', True) is False:
            continue
        try:
            if ec.get('kind') == 'lift' and ec.get('spawn'):
                ec.update(spawn_lift(stage, eid, ec['spawn']))
                print(f'[equipment] {eid} 배치 · {ec["joint"]}')
            ok[eid] = ec
        except Exception as ex:
            print(f'[equipment] {eid} 배치 실패 → 이 장비는 끔: {ex}')
    return ok


def read_vehicle_route_data(config, stage=None):
    """Read the route and shared vehicle dimensions for guides and telemetry."""
    reader = VehicleMotion(config)
    if stage is None:
        reader._bind_stage()
    else:
        reader.stage = stage
    routes = {}
    for lift in reader.route_cfg:
        enter, exit_path = reader._lift_points(lift)
        routes[lift] = {'enter': enter, 'exit': exit_path}
    length, width, _ = size_m(config['asset'])
    return {'length_m': length, 'width_m': width, 'lookahead_m': reader.lookahead, 'routes': routes}


class EquipmentRunner:
    """장비 1대 · 명령 하나씩. run_sim 이 매 프레임 step() 을 부른다."""

    def __init__(self, eid: str, cfg: dict, *, route_data=None):
        self.eid = eid
        self.link = EquipmentLink(eid)
        cls = MOTIONS.get(cfg.get('kind'))
        self.motion = cls(cfg) if cls else None
        self.cur = None
        self.stop_started = False
        self.route_pub = None
        self.route_message = None
        self.route_data = route_data
        self.next_route_publish = 0.0
        if isinstance(self.motion, VehicleMotion):
            self.route_pub = self.link.node.create_publisher(
                String, names.ns(eid, names.VEHICLE_ROUTES), 1)

    def _publish_vehicle_routes(self, sim_time):
        if self.route_pub is None or sim_time is None:
            return
        now = time.monotonic()
        if now < self.next_route_publish:
            return
        self.next_route_publish = now + 0.5
        if self.route_message is None:
            try:
                data = self.route_data
                if data is None:
                    data = read_vehicle_route_data(self.motion.config)
                self.route_message = String(data=json.dumps(data, allow_nan=False))
            except (KeyError, ValueError, RuntimeError) as exc:
                self.link.node.get_logger().warning(f'차량 동선 발행 보류: {exc}')
                return
        self.route_pub.publish(self.route_message)

    def step(self, sim_time=None):
        self.link.spin()
        self._publish_vehicle_routes(sim_time)
        if isinstance(self.motion, VehicleMotion):
            self.motion.park_if_started_on_lift(sim_time)
        if self.cur is None:
            cmd = self.link.take()
            if cmd is None:
                return
            cid, op, target = cmd
            if self.link.stop_requested(cid):        # 큐에 있는 동안 정지됨 → 움직이지 않고 정지 확인
                self.link.reply(cid, False, 'stopped')
                return
            if self.motion is None:
                self.link.reply(cid, False, 'not_implemented')
                return
            r = self.motion.start(op, target, sim_time)
            if r.startswith('fail'):
                self.link.reply(cid, False, r.split(':', 1)[-1])
                return
            self.cur = cid
            self.stop_started = False
            self.link.phase(cid, f'{op} {target}'.strip())
            return
        if self.link.stop_requested(self.cur) and not self.stop_started and sim_time is not None:
            r = self.motion.stop(sim_time)
            self.stop_started = True
        else:
            r = self.motion.step(sim_time)
        if r == 'running':
            nxt = self.link.take()
            if nxt:
                self.link.reply(nxt[0], False, 'busy')
            return
        self.link.reply(self.cur, r == 'done', '' if r == 'done' else r.split(':', 1)[-1])
        self.cur = None
