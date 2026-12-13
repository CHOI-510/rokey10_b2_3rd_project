"""장비 수동 조작 (리프트 1 · 2 · 지게차 · 차량 여러 대) · 정비구역 상태 · equipment.yaml.

GUI · CLI → /equipment/command → 여기서 검사 → /<장비>/equipment_task (EquipmentTask 액션).
로봇 시나리오와는 별개다 (1차: 작업자가 버튼으로 조작 · 2차 이후 시나리오에 묶을지 결정).

- 장비마다 동시에 명령 1개. 실행 중이면 거절, stop 은 진행 중 명령 취소.
- 비상정지면 진행 중 명령을 모두 취소하고 새 명령을 거절한다.
- 안전 규칙
    차량 입고(주차 자리 → 리프트): 리프트가 내려가 있고(lowered) 멈춰 있을 때 · 그 정비구역에 다른 차가 없을 때
    차량 출고(리프트 → 주차 자리): 리프트가 내려가 있고 멈춰 있을 때 · 그 구역 정비 작업이 끝났을 때 · 주차 자리가 비었을 때
    리프트: 차가 그 리프트로 드나드는 중이면 못 움직임
    지게차: 빈손일 때만 꺼내기(pick) · 들고 있을 때만 내려놓기(place)
- 동선 잠금 (equipment.yaml routes → locations.yaml zones): 차량 · 지게차는 로봇을 피하지 않으므로
    명령을 받을 때 그 동선 구역을 잠근다. 구역에 로봇이 있거나 가는 중이면 거절 ("로봇을 옮겨 주세요"),
    잠긴 동안 로봇은 그 구역 장소로 못 들어가고 wait 지점에서 기다린다. 장비 서버가 결과를 돌려주면(성공 · 실패 · 정지) 푼다.
    결과를 모르면(수락 · 결과 시간 초과, 통신 오류, 관제 재시작) 잠금을 유지하고, 같은 장비의 명령이 성공해야 푼다.
    잠금은 DB(equipment_locks)에 구동 전에 남겨 관제를 다시 켜도 복원한다.
- 정비구역(BayState): 작업장(locations.yaml workplaces) ↔ 리프트(workplaces.*.lift) · 차량 · 진행 중 작업을 묶어 보여준다.
- 위치 · 화물 상태는 '성공한 명령'으로 관제가 기억한다 (장비 서버가 실제 상태를 확인한 뒤 성공을 돌려주는 계약).
"""
import threading
import time

from repair_interfaces.msg import BayState, EquipmentState

STOP = 'stop'
LIFT_CONFIRMATIONS = {'confirm_stopped_lowered': 'lowered', 'confirm_stopped_raised': 'raised'}


class Equipment:
    def __init__(self, eid: str, cfg: dict, client):
        self.id = eid
        self.label = cfg.get('label', eid)
        self.kind = cfg.get('kind', '')
        self.ops = {op: list(t or []) for op, t in (cfg.get('ops') or {}).items()}
        self.home = cfg.get('home', '')
        self.client = client
        self.state = EquipmentState.IDLE
        self.position = cfg.get('start') or {'lift': 'lowered'}.get(self.kind, self.home)
        self.stop_requested = False
        self.holding = False
        self.command = ''
        self.op, self.target = '', ''
        self.phase = ''
        self.message = ''

    def busy(self) -> bool:
        return self.state == EquipmentState.BUSY

    def to_msg(self) -> EquipmentState:
        m = EquipmentState()
        m.equipment_id, m.label, m.kind = self.id, self.label, self.kind
        m.state = self.state
        if self.state != EquipmentState.BUSY and not self.client.ready():
            m.state = EquipmentState.OFFLINE
        m.position = self.position
        m.holding = self.holding
        m.command, m.phase, m.message = self.command, self.phase, self.message
        return m


class EquipmentManager:
    def __init__(self, node, cfg: dict, make_client, bays: dict = None):
        """make_client(equipment_id) → send(op, target, on_phase) -> (ok, msg) · cancel() · ready() 를 가진 객체.
        bays: {작업장: 리프트 id} (locations.yaml workplaces.*.lift)."""
        self.node = node
        self.lock = threading.Lock()
        self.items = {eid: Equipment(eid, c or {}, make_client(eid)) for eid, c in (cfg.get('equipment') or {}).items()}
        self.parking = list(cfg.get('parking') or [])
        self.bays = dict(bays or {})
        self.routes = dict(cfg.get('routes') or {})
        self.unknown = set()                 # 정지를 확인하지 못한 채 구역을 잡고 있는 장비
        self.recovering = set()
        # Configured starting positions are useful only in in-memory test rigs.
        if getattr(node, 'db', None) is not None:
            for lift in self.items.values():
                if lift.kind == 'lift':
                    self._lift_unknown(lift)
            if hasattr(node, 'create_timer'):
                node.create_timer(0.5, self._check_lift_connections)
        self._restore_locks()
        if self.recovering and hasattr(node, 'create_timer'):
            node.create_timer(0.5, self.recover_orphans)

    @staticmethod
    def _lift_unknown(lift):
        lift.position = 'unknown'
        lift.state = EquipmentState.FAILED
        lift.message = '리프트 정지 및 실제 위치 확인 필요'

    def _check_lift_connections(self):
        with self.lock:
            for lift in self.items.values():
                if lift.kind == 'lift' and not lift.busy() and not lift.client.ready():
                    self._lift_unknown(lift)

    def _confirm_lift(self, lift, position):
        with self.lock:
            if (self.node.estop or lift.kind != 'lift' or not lift.client.ready()
                    or lift.busy() or lift.id in self.recovering or lift.id in self.unknown
                    or self._vehicle_in_motion(lift.id)):
                return False, '리프트 상태 확인 접수 불가'
            lift.position, lift.state = position, EquipmentState.IDLE
            lift.message = '운영자가 실제 정지 및 위치 확인'
            self.node.events.warn(f'{lift.label}: {lift.message} ({position})')
            return True, lift.message

    def _vehicle_in_motion(self, lift_id):
        return any(v.busy() and lift_id in (v.target, v.position) for v in self._vehicles())

    def recover_orphans(self):
        """Reconcile the old action server without reissuing the command or unlocking its route."""
        with self.lock:
            for eid in sorted(self.recovering):
                equipment = self.items[eid]
                probe = getattr(equipment.client, 'recover_orphan', None)
                active = probe() if probe else None
                if active is False:
                    self.recovering.remove(eid)
                    equipment.message = '이전 목표 종료 확인 · 장비 상태 확인 전 구역 잠금 유지'
                elif active:
                    equipment.message = '이전 목표 활성 · 정지 요청 중 (구역 잠금 유지)'

    def _restore_locks(self):
        db, res = getattr(self.node, 'db', None), getattr(self.node, 'reservations', None)
        if db is None or res is None or not hasattr(db, 'equipment_locks'):
            return
        for row in db.equipment_locks():
            eid = row['equipment_id']
            res.hold_zones([row['zone']], eid)
            self.unknown.add(eid)
            e = self.items.get(eid)
            if e is not None:
                if getattr(getattr(self.node, 'mover', None), 'name', None) == 'rmf':
                    self.recovering.add(eid)
                    enable = getattr(e.client, 'enable_orphan_recovery', None)
                    if enable:
                        enable()
                e.state, e.message = EquipmentState.FAILED, '관제 재시작 · 장비 정지 확인 필요 (구역 잠금 유지)'
                if e.kind == 'lift':
                    e.position = 'unknown'
        for eid in sorted(self.unknown):
            self.node.events.error(f'장비 {eid}: 지난 명령의 종료를 모름 → 동선 구역 잠금 유지. 장비 확인 후 다시 명령')

    def to_msgs(self):
        return [e.to_msg() for e in self.items.values()]

    # ── 정비구역
    def _vehicles(self):
        return [v for v in self.items.values() if v.kind == 'vehicle']

    def vehicle_at(self, place: str):
        """그 자리(리프트 · 주차)에 있거나 그리로 오는 차 · 없으면 None."""
        for v in self._vehicles():
            if v.position == place or (v.busy() and v.target == place):
                return v
        return None

    def active_task(self, workplace: str) -> str:
        """진행 중 작업 조회는 TaskManager.active_in 하나로 (접수 제한 · 출고 제한 · 화면이 같은 규칙)."""
        tasks = getattr(self.node, 'tasks', None)
        return tasks.active_in(workplace) if tasks is not None else ''

    def bay_vehicle(self, workplace: str) -> str:
        """작업장에 들어와 '서 있는' 차 (드나드는 중이면 '')."""
        v = self.vehicle_at(self.bays.get(workplace, ''))
        return v.id if v and not v.busy() else ''

    def bay_msgs(self):
        out = []
        for wp, lift_id in self.bays.items():
            lift = self.items.get(lift_id)
            v = self.vehicle_at(lift_id)
            m = BayState()
            m.workplace, m.lift_id = wp, lift_id
            m.lift_position = lift.position if lift else ''
            m.vehicle_id = v.id if v else ''
            m.task_id = self.active_task(wp)
            if v and v.busy():
                m.state = BayState.MOVING
            elif m.task_id:
                m.state = BayState.IN_SERVICE
            elif v:
                m.state = BayState.PARKED
            else:
                m.state = BayState.EMPTY
            out.append(m)
        return out

    # ── 명령
    def command(self, eid: str, op: str, target: str = '', *, on_result=None):
        """→ (accepted, message). 수락하면 백그라운드 스레드에서 실행."""
        e = self.items.get(eid)
        if e is None:
            return False, f'없는 장비: {eid}'
        if op in LIFT_CONFIRMATIONS:
            return self._confirm_lift(e, LIFT_CONFIRMATIONS[op])
        if op == STOP:
            with self.lock:              # 접수(BUSY 표시 + begin)와 같은 잠금 → 접수 도중 들어온 정지도 이 명령에 걸림
                if not e.busy():
                    return False, f'{e.label}: 진행 중인 명령 없음'
                e.stop_requested = True
                e.client.cancel()
            return True, f'{e.label} 정지 요청'
        if op not in e.ops:
            return False, f'{e.label}: 할 수 없는 명령 {op} (가능: {", ".join(e.ops)})'
        targets = e.ops[op]
        target = (target or '').strip()
        if targets and target not in targets:
            return False, f'{e.label} {op}: target 은 {", ".join(targets)} 중 하나'
        if not targets:
            target = ''
        if self.node.estop:
            return False, '비상정지 중'
        if not e.client.ready():
            return False, f'{e.label}: 장비 서버 없음'
        with self.lock:
            if self.node.estop:          # 준비 확인하는 사이 비상정지가 눌렸을 수 있음 → 잠금 안에서 다시
                return False, '비상정지 중'
            if eid in self.recovering:
                return False, f'{e.label}: 이전 목표 종료 확인 필요'
            if e.busy():
                return False, f'{e.label}: 실행 중 ({e.command})'
            why = self._blocked(e, op, target)
            if why:
                e.message = why
                return False, f'{e.label}: {why}'
            why = self._lock_route(e, op, target) or self._save_route(e, op, target)
            if why:
                e.message = why
                return False, f'{e.label}: {why}'
            e.stop_requested = False
            e.state, e.op, e.target = EquipmentState.BUSY, op, target
            getattr(e.client, 'begin', lambda: None)()   # 이 순간부터 들어온 정지는 이 명령의 것
            e.command = f'{op} {target}'.strip()
            e.phase, e.message = '', ''
            if e.kind == 'lift':
                e.position = 'moving'
        threading.Thread(target=self._run, args=(e, op, target, on_result), daemon=True).start()
        msg = f'{e.label} {e.command}'
        self.node.events.info(f'장비 {msg}')
        return True, msg

    def _blocked(self, e, op, target):
        """안전 규칙 위반 이유 · 없으면 None. lock 안에서 부른다."""
        if e.kind == 'vehicle':
            lift_id = target if op == 'enter' else e.position
            lift = self.items.get(lift_id)
            if op == 'enter' and lift is not None and e.position in self.items:
                return f'이미 {e.position} 에 있음'
            if lift is None or lift.kind != 'lift':
                return f'리프트에 있지 않음 (지금 {e.position})' if op == 'exit' else f'{target} 리프트 없음'
            if not lift.client.ready() and not lift.busy():
                self._lift_unknown(lift)
            if lift.busy() or lift.position != 'lowered':
                return f'{lift.label} 이 내려가 있지 않음 ({lift.position})'
            if op == 'enter':
                other = self.vehicle_at(lift_id)
                if other is not None and other is not e:
                    return f'{lift.label} 에 이미 {other.label}'
            if op == 'exit':
                wp = next((w for w, l in self.bays.items() if l == lift_id), '')
                task = self.active_task(wp) if wp else ''
                if task:
                    return f'{task} 정비 진행 중 · 작업이 끝난 뒤 출고'
                other = self.vehicle_at(target)
                if other is not None and other is not e:
                    return f'{target} 에 이미 {other.label}'
        if e.kind == 'lift':
            if self._vehicle_in_motion(e.id):
                return '차량이 드나드는 중'
            if e.position == 'unknown':
                return '리프트 정지 및 실제 위치 확인 필요'
        if e.kind == 'forklift':
            if op == 'pick' and e.holding:
                return '이미 화물을 들고 있음'
            if op == 'place' and not e.holding:
                return '들고 있는 화물 없음'
        return None

    def route_zones(self, e, op, target) -> list:
        """이 명령이 지나는 구역 (equipment.yaml routes)."""
        r = self.routes.get(e.kind)
        if e.kind == 'vehicle' and isinstance(r, dict):
            lift = target if op == 'enter' else e.position
            return list(r.get(lift) or [])
        return list(r) if isinstance(r, list) else []      # 지게차: 명령 전부 (home 포함)

    def _lock_route(self, e, op, target):
        """동선 구역을 잠근다 · 못 잠그면 이유 (로봇이 있음 · 다른 장비가 씀). lock 안에서 부른다."""
        res = getattr(self.node, 'reservations', None)
        zones = self.route_zones(e, op, target)
        if res is None or not zones or not hasattr(res, 'lock_zones'):
            return None
        ok, why = res.lock_zones(zones, e.id, list(getattr(self.node, 'robots', {}).values()))
        if ok:
            return None
        if why.startswith('로봇: '):
            verb = {'enter': '입고', 'exit': '출고'}.get(op, op)
            return f'로봇이 동선에 있어 {verb}할 수 없습니다 [{why[4:]}] · 해당 로봇을 옮긴 뒤 다시 눌러 주세요'
        return why

    def _save_route(self, e, op, target):
        """잠근 구역을 구동 전에 DB 에 남긴다 · 못 남기면 이유."""
        db, zones = getattr(self.node, 'db', None), self.route_zones(e, op, target)
        if db is None or not zones or not hasattr(db, 'save_equipment_locks'):
            return None
        try:
            db.save_equipment_locks(e.id, zones)
            return None
        except Exception as ex:
            if e.id not in self.unknown:
                self._unlock_route(e, durable=False)
            return f'동선 잠금을 기록할 수 없음: {ex}'

    def _unlock_route(self, e, durable=True):
        db = getattr(self.node, 'db', None)
        if durable and db is not None and hasattr(db, 'clear_equipment_locks'):
            if not db.clear_equipment_locks(e.id):
                return False
        res = getattr(self.node, 'reservations', None)
        if res is not None and hasattr(res, 'unlock_zones'):
            res.unlock_zones(e.id)
        return True

    def _run(self, e, op, target, on_result=None):
        def on_phase(p):
            e.phase = p
        t0 = time.time()
        try:
            ok, msg = e.client.send(op, target, on_phase)
            unknown = getattr(e.client, 'unknown', False)
        except Exception as ex:                       # 장비 문제로 관제가 멈추면 안 된다
            ok, msg, unknown = False, f'내부 오류: {ex}', True
        with self.lock:
            if e.kind == 'lift' and (e.stop_requested or not e.client.ready()):
                ok, msg, unknown = False, '리프트 정지 및 실제 위치 확인 필요', True
            # 서버가 끝을 알려 준 결과만 푼다. 모르는 상태였던 장비는 성공해야 푼다.
            if (ok or not (unknown or e.id in self.unknown)) and self._unlock_route(e):
                self.unknown.discard(e.id)
            elif e.kind != 'lift' or self.route_zones(e, op, target):
                self.unknown.add(e.id)
                self.node.events.error(f'장비 {e.label}: 정지 미확인 → 동선 구역 잠금 유지')
            db = getattr(self.node, 'db', None)
            if db is not None:
                result = 'SUCCESS' if ok else ('STOPPED' if msg in ('stopped', 'CANCELED', 'FAKE_CANCELED') else 'FAILED')
                try:
                    db.equipment_done(e.id, op, target, result, msg or '', t0, time.time())
                except Exception as ex:               # DB 문제로 관제가 멈추면 안 된다
                    self.node.events.error(f'장비 이력 DB 기록 실패: {ex}')
            e.message = msg or ''
            if ok:
                self._apply(e, op, target)
                e.state = EquipmentState.IDLE
            else:
                e.state = EquipmentState.FAILED
                if e.kind == 'lift':
                    e.position = 'unknown'
        log = self.node.events.info if ok else self.node.events.warn
        log(f'장비 {e.label} {e.command} {"완료" if ok else "실패"}' + (f' · {msg}' if msg and not ok else ''))

        if on_result is not None:
            on_result((ok, msg))

    @staticmethod
    def _apply(e, op, target):
        if e.kind == 'lift':
            e.position = 'raised' if op == 'raise' else 'lowered'
        elif e.kind == 'vehicle':
            e.position = target
        elif e.kind == 'forklift':
            e.position = e.home if op == 'home' else target
            if op == 'pick':
                e.holding = True
            elif op == 'place':
                e.holding = False

    def estop(self):
        """node.estop 을 True 로 바꾼 '뒤' 부른다. 잠금 안에서 모으므로 접수 중이던 명령도
        (접수가 끝났으면) 여기서 잡히고, (아직이면) 접수 쪽 재확인에서 거절된다."""
        with self.lock:
            for e in self.items.values():
                if e.busy():
                    e.stop_requested = True
                    e.client.cancel()


class EquipmentClient:
    """/<장비>/equipment_task 액션 클라이언트 (블로킹 send · 관제 MultiThreadedExecutor 전제)."""

    def __init__(self, node, eid: str, cb, timeout: float = 300.0, accept_timeout: float = 5.0):
        from rclpy.action import ActionClient
        from repair_interfaces.action import EquipmentTask

        from repair_common import names
        self._Goal = EquipmentTask.Goal
        self.name = names.ns(eid, names.EQUIPMENT_TASK)
        self.client = ActionClient(node, EquipmentTask, self.name, callback_group=cb)
        self.timeout = timeout
        self.accept_timeout = accept_timeout
        self._goal = None
        self._lock = threading.Lock()
        self._cancel_pending = False      # goal 수락 전에 들어온 stop · 비상정지 (핸들 받는 즉시 전달)
        self._sending = False             # 명령 하나가 진행 중일 때만 정지를 기억
        self._node, self._cb = node, cb
        self._cancel_service = None

    def enable_orphan_recovery(self):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from rclpy.qos import DurabilityPolicy, QoSProfile

        self._observed_active = None
        self._cancel_at = 0.0
        self._CancelGoal = CancelGoal
        self._cancel_service = self._node.create_client(
            CancelGoal, self.name + '/_action/cancel_goal', callback_group=self._cb)
        self._node.create_subscription(
            GoalStatusArray, self.name + '/_action/status', self._observe_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=self._cb)

    def _observe_status(self, msg):
        self._observed_active = any(goal.status in (1, 2, 3) for goal in msg.status_list)

    def recover_orphan(self):
        # With no persisted UUID, the dedicated equipment server is the cancellation scope.
        # A cancel acknowledgement is not a terminal goal status.
        if self._cancel_service is None or not self.ready() or not self._cancel_service.service_is_ready():
            return None
        active = self._observed_active
        now = time.monotonic()
        if active and now >= self._cancel_at:
            self._cancel_service.call_async(self._CancelGoal.Request())
            self._cancel_at = now + 2.0
        return active

    def begin(self):
        """관제가 명령을 접수(BUSY)하는 순간 부른다."""
        with self._lock:
            self._sending, self._cancel_pending = True, False
            self.unknown = False

    def ready(self) -> bool:
        return self.client.server_is_ready()

    def cancel(self):
        with self._lock:
            gh = self._goal
            if gh is None:                # 아직 수락 전 → 기억해 뒀다가 수락되는 순간 취소 (명령 진행 중일 때만)
                if self._sending:
                    self._cancel_pending = True
                return
        gh.cancel_goal_async()

    def send(self, op, target, on_phase):
        from .clients import cancel_late_goal, wait_future
        goal = self._Goal()
        goal.operation, goal.target = op, target
        try:
            fut = self.client.send_goal_async(goal, feedback_callback=lambda f: on_phase(f.feedback.phase))
            gh = wait_future(fut, self.accept_timeout)
            if gh is None:
                # 수락 응답이 늦음 → 포기하되, 나중에라도 수락되면 그 goal 을 바로 취소 (장비가 혼자 움직이지 않게)
                fut.add_done_callback(cancel_late_goal)
                self.unknown = True
                return False, f'수락 응답 없음 ({self.accept_timeout:.0f}s) · 늦게 수락되면 취소'
            if not gh.accepted:
                return False, f'{self.name} goal 거절'
            with self._lock:
                self._goal = gh
                pending = self._cancel_pending
            if pending:
                gh.cancel_goal_async()
            res = wait_future(gh.get_result_async(), self.timeout)
            if res is None:
                gh.cancel_goal_async()
                self.unknown = True
                return False, f'시간 초과 ({self.timeout:.0f}s) → 취소'
            return bool(res.result.success), res.result.message
        finally:
            with self._lock:              # 명령 하나가 끝나면 초기화 (다음 명령에 남지 않게)
                self._goal = None
                self._sending = self._cancel_pending = False
