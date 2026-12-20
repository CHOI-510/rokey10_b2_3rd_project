"""장비 수동 조작 (리프트 1 · 2 · 차량 여러 대) · 정비구역 상태 · equipment.yaml.

GUI · CLI → /equipment/command → 여기서 검사 → /<장비>/equipment_task (EquipmentTask 액션).
로봇 시나리오와는 별개다 (1차: 작업자가 버튼으로 조작 · 2차 이후 시나리오에 묶을지 결정).

- 장비마다 동시에 명령 1개. 실행 중이면 거절, stop 은 진행 중 명령 취소.
- 비상정지면 진행 중 명령을 모두 취소하고 새 명령을 거절한다.
- 안전 규칙
    차량 입고(주차 자리 → 리프트): 리프트가 내려가 있고(lowered) 멈춰 있을 때 · 그 정비구역에 다른 차가 없을 때
    차량 출고(리프트 → 주차 자리): 리프트가 내려가 있고 멈춰 있을 때 · 그 구역 정비 작업이 끝났을 때 · 주차 자리가 비었을 때
    리프트: 차가 그 리프트로 드나드는 중이면 못 움직임
- 동선 잠금 (equipment.yaml routes → locations.yaml zones): 차량은 로봇을 피하지 않으므로
    명령을 받을 때 그 동선 구역을 잠근다. 구역에 로봇이 있거나 가는 중이면 거절 ("로봇을 옮겨 주세요"),
    잠긴 동안 로봇은 그 구역 장소로 못 들어가고 wait 지점에서 기다린다. 성공하면 푼다.
    차량이 출발한 뒤 실패 · 정지하면 길에 서 있을 수 있으므로 잠금을 유지한다(held) →
    작업자가 차 위치를 확인하고 confirm <지금 있는 자리> 를 보내야 풀린다 (다시 보낸 명령이 성공해도 풀림).
- 정비구역(BayState): 작업장(locations.yaml workplaces) ↔ 리프트(workplaces.*.lift) · 차량 · 진행 중 작업을 묶어 보여준다.
- 위치 상태는 '성공한 명령'으로 관제가 기억한다 (장비 서버가 실제 상태를 확인한 뒤 성공을 돌려주는 계약).
"""
import threading
import time

from repair_common.config_loader import load_timing
from repair_interfaces.msg import BayState, EquipmentState

from .vehicle_interlock import point_in_regions, rect_polygon

STOP = 'stop'
CONFIRM = 'confirm'    # 차량: 멈춘 차의 위치 확인 → 구역 해제 (장비 서버로는 보내지 않는다)
# 차가 출발하지 않은 것이 분명한 실패 (goal 거절 · Isaac VehicleMotion.start 의 시작 전 거절)
NOT_STARTED = ('전송 전 취소', '전송 전 인터록', 'goal 거절', 'physics_not_playing',
               'vehicle_route_busy', 'unknown_op', 'unknown_lift', 'unknown_parking')
LANE_ACK_SEC = 5.0     # L3-A: 구역 잠금 후 RMF lane 닫힘 확인을 기다리는 최대 시간


class Equipment:
    def __init__(self, eid: str, cfg: dict, client):
        self.id = eid
        self.label = cfg.get('label', eid)
        self.kind = cfg.get('kind', '')
        self.ops = {op: list(t or []) for op, t in (cfg.get('ops') or {}).items()}
        self.client = client
        self.state = EquipmentState.IDLE
        self.position = cfg.get('start') or {'lift': 'lowered'}.get(self.kind, '')
        self.command = ''
        self.op, self.target = '', ''
        self.phase = ''
        self.message = ''
        self.held = False          # 길에 멈췄을 수 있음 → 동선 구역 잠금 유지 중
        self.sweep = None
        self.interlock_stop = False
        self.evacuated = False     # 이 장비 때문에 대피시킨 로봇이 있음 (구역을 풀 때 되돌린다)

    def busy(self) -> bool:
        return self.state == EquipmentState.BUSY

    def to_msg(self) -> EquipmentState:
        m = EquipmentState()
        m.equipment_id, m.label, m.kind = self.id, self.label, self.kind
        m.state = self.state
        if self.state != EquipmentState.BUSY and not self.client.ready():
            m.state = EquipmentState.OFFLINE
        m.position = self.position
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
        self.interlock = None
        interlock_config = cfg.get('vehicle_path_interlock') or {}
        profile = getattr(getattr(node, 'capabilities', None), 'profile', '')
        if interlock_config.get('enabled') and profile not in ('fake', 'fake_slots'):
            from rclpy.clock import Clock, ClockType

            from .vehicle_interlock import VehicleInterlock

            self.interlock = VehicleInterlock(node, [e.id for e in self._vehicles()], interlock_config)
            node.create_timer(0.1, self._monitor_vehicle_routes, callback_group=node.cb,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))

    def to_msgs(self):
        return [e.to_msg() for e in self.items.values()]

    # ── 정비구역
    def _vehicles(self):
        return [v for v in self.items.values() if v.kind == 'vehicle']

    def vehicle_at(self, place: str):
        """그 자리(리프트 · 주차)에 있거나 그리로 오는 차 · 없으면 None."""
        for v in self._vehicles():
            if v.position == place or ((v.busy() or v.held) and v.target == place):
                return v
        return None

    def active_task(self, workplace: str) -> str:
        """진행 중 작업 조회는 TaskManager.active_in 하나로 (접수 제한 · 출고 제한 · 화면이 같은 규칙)."""
        tasks = getattr(self.node, 'tasks', None)
        return tasks.active_in(workplace) if tasks is not None else ''

    def bay_vehicle(self, workplace: str) -> str:
        """작업장에 들어와 '서 있는' 차 (드나드는 중 · 길에 멈춰 위치 확인 전이면 '')."""
        v = self.vehicle_at(self.bays.get(workplace, ''))
        return v.id if v and not v.busy() and not v.held else ''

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
            if v and (v.busy() or v.held):        # 위치 확인 전에는 입고 완료로 보이지 않게 한다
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
    def command(self, eid: str, op: str, target: str = ''):
        """→ (accepted, message). 수락하면 백그라운드 스레드에서 실행."""
        e = self.items.get(eid)
        if e is None:
            return False, f'없는 장비: {eid}'
        if op == STOP:
            with self.lock:              # 접수(BUSY 표시 + begin)와 같은 잠금 → 접수 도중 들어온 정지도 이 명령에 걸림
                if not e.busy():
                    return False, f'{e.label}: 진행 중인 명령 없음'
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
        if op == CONFIRM:
            return self._confirm(e, target)
        if not e.client.ready():
            return False, f'{e.label}: 장비 서버 없음'
        with self.lock:
            if self.node.estop:          # 준비 확인하는 사이 비상정지가 눌렸을 수 있음 → 잠금 안에서 다시
                return False, '비상정지 중'
            if e.busy():
                return False, f'{e.label}: 실행 중 ({e.command})'
            why = self._blocked(e, op, target)
            if why:
                e.message = why
                return False, f'{e.label}: {why}'
            why = self._lock_route(e, op, target)
            pending = False
            if why and why.startswith('로봇이 동선에') and self._evac_ok(e, op, target):
                why, pending = None, True                      # 구역 안 로봇은 자동 대피 뒤 잠근다 (스레드에서)
            elif why and why.startswith('로봇이 동선에') and self._evac_on():
                why = f'{why} · 자동 대피 불가: {self._evac_reason(e, op, target)}'
            if why:
                e.message = why
                if e.kind == 'vehicle' and self.interlock is not None:
                    return False, why
                return False, f'{e.label}: {why}'
            e.pending_evac = pending
            e.pending_preempt = getattr(self, '_last_preempt', [])
            self._last_preempt = []
            e.state, e.op, e.target = EquipmentState.BUSY, op, target
            getattr(e.client, 'begin', lambda: None)()   # 이 순간부터 들어온 정지는 이 명령의 것
            e.command = f'{op} {target}'.strip()
            e.phase, e.message = '', ''
            e.interlock_stop = False
            if e.kind == 'lift':
                e.position = 'moving'
        msg = f'{e.label} {op} {target}'.strip()
        if e.sweep is not None:
            self.node.events.info(f'장비 {msg} 승인 · 활성 로봇 위치 확인 · 이동 예상 영역 비점유 · 동선 예약',
                                  category='equipment')
        else:
            self.node.events.info(f'장비 {msg}')
        threading.Thread(target=self._run, args=(e, op, target), daemon=True).start()
        return True, msg

    def _confirm(self, e, place):
        """멈춘 차가 지금 place 에 있다고 작업자가 확인 → 위치 기록 · 구역 해제 · 대피 로봇 복귀."""
        with self.lock:
            if e.busy():
                return False, f'{e.label}: 실행 중 ({e.command})'
            if not e.held:
                return False, f'{e.label}: 확인할 것 없음 (잠금 유지 중이 아님)'
            other = self.vehicle_at(place)
            if other is not None and other is not e:
                return False, f'{place} 에 이미 {other.label}'
            e.position, e.held = place, False
            e.state, e.command, e.phase, e.message = EquipmentState.IDLE, '', '', ''
            evacuated, e.evacuated = e.evacuated, False
            self._unlock_route(e)
        db = getattr(self.node, 'db', None)
        if db is not None:
            try:
                now = time.time()
                db.equipment_done(e.id, CONFIRM, place, 'SUCCESS', '작업자 위치 확인', now, now)
            except Exception as ex:
                self.node.events.error(f'장비 이력 DB 기록 실패: {ex}')
        if evacuated:
            threading.Thread(target=self.node.evac.restore, args=(e.id,), daemon=True).start()
        msg = f'{e.label} 위치 확인: {place} · 동선 구역 해제'
        self.node.events.info(f'장비 {msg}')
        return True, msg

    def _blocked(self, e, op, target):
        """안전 규칙 위반 이유 · 없으면 None. lock 안에서 부른다."""
        if e.kind == 'vehicle':
            # 다른 목적지를 받으면 target 이 바뀌어, 차가 걸쳐 있을 수 있는 리프트의 보호가 사라진다
            if e.held and self.interlock is not None:
                return '차량 정지와 현재 위치 확인 후 동선 예약을 해제해주세요'
            if e.held and (op, target) != (e.op, e.target):
                return f'길에 멈춘 차 위치 확인 필요 · 같은 명령({e.command}) 재시도나 위치 확인만 가능'
            lift_id = target if op == 'enter' else e.position
            lift = self.items.get(lift_id)
            if op == 'enter' and lift is not None and e.position in self.items:
                return f'이미 {e.position} 에 있음'
            if lift is None or lift.kind != 'lift':
                return f'리프트에 있지 않음 (지금 {e.position})' if op == 'exit' else f'{target} 리프트 없음'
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
            for v in self._vehicles():
                if (v.busy() or v.held) and (v.target == e.id or v.position == e.id):
                    return f'{v.label} 이 드나드는 중' if v.busy() else f'{v.label} 위치 확인 필요 (길에 멈춤)'
        return None

    def route_zones(self, e, op, target) -> list:
        """이 명령이 지나는 구역 (equipment.yaml routes)."""
        r = self.routes.get(e.kind)
        if e.kind == 'vehicle' and isinstance(r, dict):
            lift = target if op == 'enter' else e.position
            return list(r.get(lift) or [])
        return list(r) if isinstance(r, list) else []

    def _lock_route(self, e, op, target):
        """동선 구역을 잠근다 · 못 잠그면 이유 (로봇이 있음 · 다른 장비가 씀). lock 안에서 부른다."""
        res = getattr(self.node, 'reservations', None)
        zones = self.route_zones(e, op, target)
        self._last_preempt = []
        if e.kind == 'vehicle' and self.interlock is not None:
            if getattr(self.node.mover, 'name', '') != 'reservations':
                return '차량 동선 인터록에 reservations 이동 백엔드가 필요합니다'
            lift = target if op == 'enter' else e.position
            try:
                payload, sweep = self.interlock.route(e.id, lift, op)
            except (KeyError, TypeError, ValueError) as exc:
                return f'차량 이동 예상 경로 확인 실패 ({exc})'
            preempt = []
            robots = list(getattr(self.node, 'robots', {}).values())
            ok, why = res.lock_zones(
                zones, e.id, robots,
                vehicle_check=lambda: self.interlock.occupancy(sweep),
                sweep_regions=sweep, out_preempt=preempt,
            )
            if ok:
                e.sweep = payload, sweep
                self._last_preempt = preempt
            return None if ok else why
        if res is None or not zones or not hasattr(res, 'lock_zones'):
            return None
        preempt = [] if e.kind == 'vehicle' else None
        ok, why = res.lock_zones(
            zones, e.id, list(getattr(self.node, 'robots', {}).values()),
            **({'vehicle_check': (lambda: None), 'out_preempt': preempt} if e.kind == 'vehicle' else {}),
        )
        if ok:
            if preempt:
                self._last_preempt = preempt
            return None
        if why.startswith('로봇: '):
            verb = {'enter': '입고', 'exit': '출고'}.get(op, op)
            return f'로봇이 동선에 있어 {verb}할 수 없습니다 [{why[4:]}] · 해당 로봇을 옮긴 뒤 다시 눌러 주세요'
        return why

    def _evac_on(self) -> bool:
        evac = getattr(self.node, 'evac', None)
        return bool(evac and evac.enabled())

    def _evac_reason(self, e, op, target):
        return self.node.evac.check(self.route_zones(e, op, target))[1]

    def _evac_ok(self, e, op, target) -> bool:
        return self._evac_on() and self.node.evac.check(self.route_zones(e, op, target))[0]

    def _evacuate_and_lock(self, e, op, target, on_phase) -> tuple:
        """자동 대피 → 이탈 · 정지 확인 → 구역 잠금. 실패하면 대피시킨 로봇을 되돌린다."""
        on_phase('로봇 대피 중')
        zones = self.route_zones(e, op, target)
        ok, why = self.node.evac.clear(zones, e.id, on_phase)
        if ok:
            with self.lock:
                why = self._lock_route(e, op, target)
            ok = why is None
        if not ok:
            self.node.evac.restore(e.id)
        return ok, why or ''

    def _unlock_route(self, e):
        e.sweep = None
        res = getattr(self.node, 'reservations', None)
        if res is not None and hasattr(res, 'unlock_zones'):
            res.unlock_zones(e.id)

    def _lanes_closed(self, e, op, target) -> bool:
        """L3-A: 동선 구역을 RMF lane closure 로 알렸으면 adapter 의 닫힘 확인(ack)을 기다린다. 꺼져 있으면 바로 True."""
        res = getattr(self.node, 'reservations', None)
        if res is None or not getattr(res, 'zone_lanes', False) or not self.route_zones(e, op, target):
            return True
        deadline = time.monotonic() + LANE_ACK_SEC
        while not res.lanes_synced():
            if self.node.estop or time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        return True

    def _vehicle_route_problem(self, e):
        if e.sweep is None:
            return ''
        payload, regions = e.sweep
        if not self.interlock.route_current(e.id, payload):
            return '차량 경로 정보 변경 또는 만료'
        return self.interlock.occupancy(regions)

    def _monitor_vehicle_routes(self):
        stops = []
        with self.lock:
            for e in self._vehicles():
                if not e.busy() or e.interlock_stop:
                    continue
                why = self._vehicle_route_problem(e)
                if why:
                    e.interlock_stop = True
                    e.client.cancel()
                    stops.append((e.id, why))
        for eid, why in stops:
            self.node.events.warn(f'{eid} 차량 인터록 정지 요청 · {why}', category='equipment')

    def _preempt_robots_for_vehicle(self, e, robots, on_phase) -> tuple[bool, str]:
        """차량 구역 진입 전 접근 로봇을 일시 정지시키고 구역 외부 정지를 확인한다."""
        if not robots:
            return True, ''
        on_phase('접근 로봇 정지 중')
        res = getattr(self.node, 'reservations', None)
        ops = getattr(self.node, 'ops', None)
        for r in robots:
            self.node.events.info(
                f'{e.id} 차량 동선 확보 → {r.id} 구역 앞 정지 요청',
                robot_id=r.id, task_id=getattr(r, 'task_id', ''), category='equipment',
            )
            if hasattr(r, 'preempt_for_vehicle'):
                r.preempt_for_vehicle()
            else:
                r.vehicle_preempted = True
                r.cancel()
        timeout = float(load_timing().get('vehicle_interlock_wall_s', 5.0))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if getattr(self.node, 'estop', False):
                return False, '비상정지'
            still_moving = [r.id for r in robots if res is not None and r.id in res.local_moves]
            if not still_moving:
                unstopped = [
                    r.id for r in robots
                    if ops is not None and hasattr(ops, 'stop_confirmed') and not ops.stop_confirmed(r)
                ]
                if not unstopped:
                    rect_polys = [
                        rect_polygon(res.zones[z]['rect'])
                        for z in self.route_zones(e, e.op, e.target)
                        if res is not None and len(res.zones.get(z, {}).get('rect') or ()) == 4
                    ]
                    for r in robots:
                        rx, ry = getattr(r, 'x', None), getattr(r, 'y', None)
                        if rect_polys and rx is not None and ry is not None and res is not None:
                            if point_in_regions(float(rx), float(ry), rect_polys, res.robot_radius(r.id)):
                                return False, f'전송 전 인터록 · {r.id} 차량 구역 내부 진입'
                    return True, ''
            if res is not None and hasattr(res, 'wait_tick'):
                res.wait_tick(0.05)
            else:
                time.sleep(0.05)
        pending = [r.id for r in robots if res is not None and r.id in res.local_moves]
        return False, f'전송 전 인터록 · 접근 로봇 정지 미확인 [{", ".join(pending or [r.id for r in robots])}]'

    def _run(self, e, op, target):
        def on_phase(p):
            e.phase = p
        t0 = time.time()
        sent = False
        try:
            pre_ok, pre_msg = True, ''
            if getattr(e, 'pending_evac', False):
                pre_ok, pre_msg = self._evacuate_and_lock(e, op, target, on_phase)
                e.evacuated = pre_ok or e.evacuated
            if pre_ok and getattr(e, 'pending_preempt', None):
                pre_ok, pre_msg = self._preempt_robots_for_vehicle(e, e.pending_preempt, on_phase)
            e.pending_preempt = []
            if not pre_ok:
                ok, msg = False, pre_msg
            elif self._lanes_closed(e, op, target):
                with self.lock:
                    why = self._vehicle_route_problem(e)
                if why:
                    ok, msg = False, f'전송 전 인터록 · {why}'
                else:
                    sent = True
                    ok, msg = e.client.send(op, target, on_phase)
            else:
                ok, msg = False, 'RMF lane 닫힘 확인 실패 · 장비 명령 보내지 않음'
        except Exception as ex:                       # 장비 문제로 관제가 멈추면 안 된다
            ok, msg = False, f'내부 오류: {ex}'
        moved = sent and not any(w in (msg or '') for w in NOT_STARTED)
        hold = (e.kind == 'vehicle' and not ok and (moved or e.held)
                and (e.sweep is not None or bool(self.route_zones(e, op, target))))
        e.pending_evac = False
        if not hold:                                  # 성공 · 출발 전 실패 · 리프트
            with self.lock:
                self._unlock_route(e)
            if e.evacuated:
                self.node.evac.restore(e.id)          # 구역 해제 · 정지 확인 뒤 원래 자리로 복귀 → 작업 재개
                e.evacuated = False
        db = getattr(self.node, 'db', None)
        if db is not None:
            result = 'SUCCESS' if ok else ('STOPPED' if msg in ('stopped', 'CANCELED', 'FAKE_CANCELED') else 'FAILED')
            try:
                db.equipment_done(e.id, op, target, result, msg or '', t0, time.time())
            except Exception as ex:                   # DB 문제로 관제가 멈추면 안 된다
                self.node.events.error(f'장비 이력 DB 기록 실패: {ex}')
        with self.lock:
            e.message = msg or ''
            e.held = hold
            if hold:
                e.message = f'길에 멈췄을 수 있음 · 구역 잠금 유지 · 차 위치 확인 필요 ({msg or "실패"})'
            if ok:
                self._apply(e, op, target)
                e.state = EquipmentState.IDLE
            else:
                e.state = EquipmentState.FAILED
                if e.kind == 'lift':
                    e.position = 'unknown'            # 중간에 멈춤 → 작업자 확인
        ev = self.node.events
        log = ev.info if ok else ev.error if hold else ev.warn
        log(f'장비 {e.label} {e.command} {"완료" if ok else "실패"}' + (f' · {e.message}' if e.message and not ok else ''))

    @staticmethod
    def _apply(e, op, target):
        if e.kind == 'lift':
            e.position = 'raised' if op == 'raise' else 'lowered'
        elif e.kind == 'vehicle':
            e.position = target
    def estop(self):
        """node.estop 을 True 로 바꾼 '뒤' 부른다. 잠금 안에서 모으므로 접수 중이던 명령도
        (접수가 끝났으면) 여기서 잡히고, (아직이면) 접수 쪽 재확인에서 거절된다."""
        with self.lock:
            for e in self.items.values():
                if e.busy():
                    e.client.cancel()


class EquipmentClient:
    """/<장비>/equipment_task 액션 클라이언트 (블로킹 send · 관제 MultiThreadedExecutor 전제)."""

    def __init__(self, node, eid: str, cb, timeout: float | None = None, accept_timeout: float | None = None):
        from rclpy.action import ActionClient
        from repair_interfaces.action import EquipmentTask

        from repair_common import names
        vt = load_timing()['vehicle']
        self._Goal = EquipmentTask.Goal
        self.name = names.ns(eid, names.EQUIPMENT_TASK)
        self.client = ActionClient(node, EquipmentTask, self.name, callback_group=cb)
        self.timeout = float(vt['control_s'] if timeout is None else timeout)
        self.accept_timeout = float(vt['accept_s'] if accept_timeout is None else accept_timeout)
        self._goal = None
        self._lock = threading.Lock()
        self._cancel_pending = False      # goal 수락 전에 들어온 stop · 비상정지 (핸들 받는 즉시 전달)
        self._sending = False             # 명령 하나가 진행 중일 때만 정지를 기억 (끝난 뒤 온 정지가 다음 명령을 죽이지 않게)

    def begin(self):
        """관제가 명령을 접수(BUSY)하는 순간 부른다."""
        with self._lock:
            self._sending, self._cancel_pending = True, False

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
            with self._lock:
                if self._cancel_pending:
                    return False, '전송 전 취소'
                fut = self.client.send_goal_async(goal, feedback_callback=lambda f: on_phase(f.feedback.phase))
            gh = wait_future(fut, self.accept_timeout)
            if gh is None:
                # 수락 응답이 늦음 → 포기하되, 나중에라도 수락되면 그 goal 을 바로 취소 (장비가 혼자 움직이지 않게)
                fut.add_done_callback(cancel_late_goal)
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
                return False, f'시간 초과 ({self.timeout:.0f}s) → 취소'
            return bool(res.result.success), res.result.message
        finally:
            with self._lock:              # 명령 하나가 끝나면 초기화 (다음 명령에 남지 않게)
                self._goal = None
                self._sending = self._cancel_pending = False
