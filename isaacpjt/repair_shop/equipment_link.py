"""Isaac 쪽 장비 명령 수신 · 실행 (PC A · isaac_python 전용) · 리프트 1 · 2 · 지게차 · 차량

표준 메시지(std_msgs/String)만 쓴다. repair_interfaces import 금지.
반드시 enable_extension('isaacsim.ros2.bridge') + simulation_app.update() 이후에 import 한다.

약속 (docs/EQUIPMENT.md · ROS 쪽은 repair_equipment/equipment_bridge_server.py)
  구독 /<장비>/equip_cmd    : "<id> <operation> [target]"  |  "<id> stop"
  발행 /<장비>/equip_result : "<id> ok"  |  "<id> fail <이유>"  |  "<id> phase <진행>"

구성
  EquipmentLink   : ROS 토픽 받기 · 결과 보내기 (arm_link.ArmLink 와 같은 구조)
  EquipmentRunner : 명령 1개씩 실행 · stop 처리 · 매 프레임 step()
  LiftMotion      : 리프트 프리즘 조인트 drive 목표 높이 → PhysX 조인트 위치와 안정화로 완료 판정 (상엽 carlift_test.py 방식)
  spawn_equipment : Play 전에 리프트를 Station 자리에 불러옴 (lift_setup.py)
  (지게차 · 차량) : TODO(상엽) — 같은 모양의 클래스를 만들어 MOTIONS 에 등록

sim_config.yaml 예
  equipment:
    lift_1: {kind: lift, spawn: {station: /World/Station1, car: true, car_placeholder: /World/Car1}}
    lift_2: {kind: lift, spawn: {station: /World/Station2}}
    # 이미 장면에 있는 리프트면 spawn 대신 joint · carriage 경로를 직접
    # lift_1: {kind: lift, joint: /World/car_lift/car_lift/LiftPrismaticJoint, carriage: /World/car_lift/car_lift/car_lift_carriage}
"""
import math
import time

import rclpy
from std_msgs.msg import String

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
    TIMEOUT = 30.0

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


MOTIONS = {'lift': LiftMotion}      # TODO(상엽 · 2차): 'forklift': ForkliftMotion, 'vehicle': VehicleMotion


def spawn_equipment(cfg_equipment: dict):
    """Play 전에 부른다. spawn 이 있는 장비를 장면에 불러오고 joint · carriage 경로를 채운다.
    실패해도 로봇 쪽은 돌아가야 하므로 그 장비만 끄고 계속한다. 반환: 쓸 수 있는 장비 설정 dict."""
    import omni.usd
    from lift_setup import spawn_lift
    stage = omni.usd.get_context().get_stage()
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


class EquipmentRunner:
    """장비 1대 · 명령 하나씩. run_sim 이 매 프레임 step() 을 부른다."""

    def __init__(self, eid: str, cfg: dict):
        self.eid = eid
        self.link = EquipmentLink(eid)
        cls = MOTIONS.get(cfg.get('kind'))
        self.motion = cls(cfg) if cls else None
        self.cur = None
        self.stop_started = False

    def step(self, sim_time=None):
        self.link.spin()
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
