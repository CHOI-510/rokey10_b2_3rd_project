"""관제 노드 진입점 (PC B).

구성 요소를 조립하고, 외부 인터페이스를 연다.
  서비스  /work/request  /work/done  /work/cancel  /robot/summon  /inventory/adjust  /control/estop
          /equipment/command (리프트 · 차량 수동 조작)
  토픽    /control/status (SystemStatus)
  호출    /robotN/move_to  /robotN/pick_place  /vision/detect  /<장비>/equipment_task
  기록    ~/.ros/repair.db (재고 · 작업 이력 · 알림) — 파라미터 db_path

원칙: 기능 노드끼리는 직접 통신하지 않는다. 모든 흐름은 여기를 거친다.
"""
import functools
import os
from pathlib import Path
import threading
import time
import traceback

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import CooperativeTransport
from repair_interfaces.msg import RobotState, TaskState  # noqa: F401
from repair_interfaces.srv import (EquipmentCommand, InventoryAdjust, OpsCommand, Summon, TaskCancel, WorkDone,
                                   WorkRequest)
from std_srvs.srv import SetBool, Trigger

from repair_common import names
from repair_common.config_loader import (ConfigLoader, active_robot_ids, load_capabilities, load_equipment, load_inventory,
                                         load_locations, load_cooperative_policy, load_robots)

from .allocator import Allocator
from .battery_model import BatteryModel
from .capabilities import Capabilities
from .clients import DetectClient, RobotHandle
from .equipment import EquipmentClient, EquipmentManager
from repair_database.db import default_path, open_db
from .evacuation import Evacuation
from .scenarios import retail_supply
from .events import EventLog
from .inventory import Inventory
from .move_backend import BACKENDS
from .operator_recovery import OperatorRecoveries
from .ops import Ops, SessionManager, parse_preloaded_handoffs
from .reservations import Reservations
from .scenario_fsm import ScenarioRunner
from .status_monitor import StatusMonitor
from .summon import TimedSummonRunner
from .task_manager import TaskManager


def safe(handler):
    """서비스 콜백에서 예외가 나도 관제 노드가 죽지 않게: 로그 남기고 거절 응답."""
    @functools.wraps(handler)
    def wrapper(self, req, res):
        try:
            session = getattr(self, 'demo_session', None)
            if session is not None and not (handler.__name__ == 'on_estop' and req.data):
                if not self._demo_admission_open():
                    res.message = '시연 초기화 중 · 관제 Ready 대기'
                    if hasattr(res, 'code'):
                        res.code = 'DEMO_NOT_READY'
                    return res
            return handler(self, req, res)
        except Exception as ex:
            self.get_logger().error(f'{handler.__name__} 예외: {ex}\n{traceback.format_exc()}')
            for field, value in (('accepted', False), ('success', False), ('message', f'관제 내부 오류: {ex}')):
                if hasattr(res, field):
                    setattr(res, field, value)
            return res
    return wrapper


class ControlNode(Node):
    def __init__(self, backend_factory=None):
        super().__init__('control_node')
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.estop = False
        self.estop_generation = 0
        self.operator_recoveries = OperatorRecoveries(self)
        demo_session = os.environ.get('REPAIR_DEMO_SESSION')
        self.demo_session = Path(demo_session) if demo_session else None
        self.demo_distributed = os.environ.get('REPAIR_DEMO_DISTRIBUTED') == '1'
        self._demo_ready_announced = False

        self._db_error_told = False
        self.db, db_warning = open_db(self.declare_parameter('db_path', default_path()).value,
                                      on_error=self._on_db_error)
        self.events = EventLog(self.get_logger(), self.db, keep=150)
        self.db_warning = db_warning
        if db_warning:
            self.events.error(db_warning)
        pending = self.db.unfinished_for_item(names.FRONT_BUMPER)
        if pending:
            self.db.close()
            raise RuntimeError(f'협동 작업 정지 상태 복구 필요: {", ".join(pending)} · 관제 재시작 차단 · '
                               f'로봇과 범퍼를 확인한 뒤 ros2 run repair_control coop_recover --db {self.db.path}')
        cooperative = self.declare_parameter('cooperative_transport', False).value
        self.cooperative_client = None
        if cooperative and not db_warning and self.db.path != ':memory:':
            self.cooperative_client = ActionClient(
                self, CooperativeTransport, names.COOPERATIVE_TRANSPORT, callback_group=self.cb)
        self.cooperative_timeout = self.declare_parameter('cooperative_timeout', 1800.0).value
        self.cooperative_stop_timeout = self.declare_parameter('cooperative_stop_timeout', 30.0).value
        orphans = self.db.abort_unfinished()            # 지난 실행에서 끝나지 않은 작업 → 취소로 닫음
        if orphans:
            self.events.warn(f'관제 재시작 · 미완료 작업 {len(orphans)}건 취소 처리 ({", ".join(orphans)}) · '
                             '트레이 · 로봇 위치 · 재고를 확인하세요')
        self.capabilities = Capabilities(load_capabilities(), str(self.declare_parameter('capabilities_profile', 'real').value))
        self.stock_validation = self.declare_parameter('stock_validation', False).value
        self.real_mode = bool(self.declare_parameter('real_mode', False).value)    # True 면 provisional 장소 이동 거절
        apply_demo = bool(self.declare_parameter('apply_demo_inventory', False).value)
        self.toolbox_batch_cleanup = self.declare_parameter('toolbox_batch_cleanup', False).value
        self.worker_tray_approaches = ConfigLoader().load(
            'manipulation/observation_profiles.yaml')['profiles']['workbench_empty_slot'].get('mobile_approaches', {})
        self.toolbox_supply_only = self.declare_parameter('toolbox_supply_only', False).value
        self.toolbox_direct_approach = self.declare_parameter('toolbox_direct_approach', False).value
        self.toolbox_staged = self.declare_parameter('toolbox_staged', False).value or self.toolbox_supply_only
        self.pick_retry_sec = float(self.declare_parameter('pick_retry_sec', 2.0).value)

        self.get_logger().info(f'Common config: {ConfigLoader().directory}')
        self.locs = load_locations()
        robots_cfg = load_robots()
        # 가동 로봇: PC A 에서 실제로 띄운 로봇만 (pc_a robots:= 와 같은 값) · 비우면 robots.yaml 전부
        active = [s.strip() for s in str(self.declare_parameter('robots', '').value).split(',') if s.strip()]
        move_backend = self.declare_parameter('move_backend', backend_factory.name if backend_factory else 'reservations').value
        factories = {**BACKENDS, **({backend_factory.name: backend_factory} if backend_factory else {})}
        if move_backend not in factories:
            raise RuntimeError(f'이동 backend를 사용할 수 없음: {move_backend}')
        if self.stock_validation and (self.real_mode or self.capabilities.profile.startswith('fake')
                                      or move_backend != 'reservations'):
            raise RuntimeError('stock_validation requires simulated reservations operation')
        factory = factories[move_backend]
        if getattr(factory, 'requires_explicit_robots', False) and not active:
            raise RuntimeError(f'{move_backend}: robots:= 지정이 필요합니다')
        unknown = [r for r in active if r not in robots_cfg['robots']]
        if unknown:
            raise RuntimeError(f'robots.yaml 에 없는 로봇: {unknown}')
        self.provisional = {n for n, d in self.locs['locations'].items() if d.get('status') == 'provisional'}
        active = active or active_robot_ids(robots_cfg)
        self.robots = {rid: RobotHandle(self, rid, rc, self.locs, self.cb)
                       for rid, rc in robots_cfg['robots'].items() if not active or rid in active}
        self.detector = DetectClient(self, self.cb)
        enable_runtime = self.declare_parameter('runtime_preflight', False).value
        if enable_runtime and self.capabilities.profile not in ('fake', 'fake_slots') and move_backend == 'reservations':
            from .runtime_preflight import RuntimePreflight

            for robot in self.robots.values():
                robot.runtime_preflight = RuntimePreflight(self, robot, self.cb)
        self.tasks = TaskManager(self.locs, start_seq=self.db.next_task_seq())
        self.allocator = Allocator(robots_cfg['battery']['assign_min'])
        self.battery = BatteryModel(robots_cfg['battery'])
        self.battery_safe_min = float(robots_cfg['battery'].get('safe_min', 0.0))
        self.table_retry_sec = float(self.declare_parameter('table_retry_sec', 5.0).value)
        self.sessions = SessionManager(self)
        # Demo shortcut: start with items already handed off to a workplace (as after a finished supply).
        for workplace, item in parse_preloaded_handoffs(self.declare_parameter('preloaded_handoffs', '').value):
            if workplace not in self.locs['workplaces'] or item not in self.locs['items']:
                raise ValueError(f'preloaded_handoffs: unknown workplace or item {workplace}:{item}')
            self.sessions.handoff(workplace, 'PRELOAD', [item], [''])
            self.get_logger().info(f'시작 인계 기록 반영 · {workplace} ← {item}')
        self.policy = load_cooperative_policy()
        self.ops = Ops(self)
        self.evac = Evacuation(self)
        self.inventory = Inventory(self.db.load_inventory(load_inventory()), on_change=self.db.save_inventory)
        self.demo_inventory = load_inventory().get('demo') or {}
        if apply_demo:
            self._apply_demo()
        self.reservations = Reservations(self.locs.get('zones'))
        for r in self.robots.values():
            self.reservations.try_acquire(r.home, r.id)
        self.mover = factory(self)
        equipment_cfg = load_equipment()
        # Demo shortcut: equipment that is already somewhere else when control starts (a vehicle on a lift).
        for eid, place in parse_preloaded_handoffs(self.declare_parameter('equipment_start', '').value):
            spec = (equipment_cfg.get('equipment') or {}).get(eid)
            if spec is None or place not in [t for targets in (spec.get('ops') or {}).values() for t in targets or []]:
                raise ValueError(f'equipment_start: unknown equipment or position {eid}:{place}')
            spec['start'] = place
            self.get_logger().info(f'시작 장비 위치 반영 · {eid} @ {place}')
        self.equipment = EquipmentManager(
            self, equipment_cfg, lambda eid: EquipmentClient(self, eid, self.cb),
            bays={wp: c['lift'] for wp, c in self.locs['workplaces'].items() if c.get('lift')})
        self.monitor = StatusMonitor(self, self.cb)
        if move_backend == 'reservations' and not self.capabilities.profile.startswith('fake'):
            from .toolbox_pose import ToolboxPose
            self.toolbox_pose = ToolboxPose(self, self.cb)

        self.create_service(WorkRequest, names.WORK_REQUEST, self.on_work_request, callback_group=self.cb)
        self.create_service(WorkDone, names.WORK_DONE, self.on_work_done, callback_group=self.cb)
        self.create_service(TaskCancel, names.TASK_CANCEL, self.on_task_cancel, callback_group=self.cb)
        self.create_service(Summon, names.SUMMON, self.on_summon, callback_group=self.cb)
        self.create_service(InventoryAdjust, names.INVENTORY_ADJUST, self.on_inventory_adjust, callback_group=self.cb)
        self.create_service(OpsCommand, names.OPS_COMMAND, self.on_ops_command, callback_group=self.cb)
        self.create_service(OpsCommand, names.OPERATOR_RECOVERY, self.on_operator_recovery, callback_group=self.cb)
        self.create_service(Trigger, names.INVENTORY_APPLY_DEMO, self.on_apply_demo, callback_group=self.cb)
        self.create_service(SetBool, names.ESTOP, self.on_estop, callback_group=self.cb)
        self.create_service(EquipmentCommand, names.EQUIPMENT_COMMAND, self.on_equipment, callback_group=self.cb)

        if self.demo_session is not None:
            self.create_timer(0.5, self._publish_demo_ready)
            self.events.info('시연 초기화 · 로봇 및 장비 Ready 대기')

        self.events.info(f'관제 시작 · 로봇 {len(self.robots)}대({",".join(self.robots)}) · 장비 {len(self.equipment.items)}대 · '
                         f'이동 {self.mover.name} · DB {self.db.path}')

    def _demo_admission_open(self):
        session = self.demo_session
        if (session / 'stopped').exists() or not (session / 'ready').is_file():
            return False
        if not self.demo_distributed:
            return True
        from repair_common.demo_session import LEASE_SECONDS
        try:
            age = time.time() - (session / 'admit').stat().st_mtime
        except OSError:
            return False
        return 0 <= age < LEASE_SECONDS

    def _publish_demo_ready(self):
        session = self.demo_session
        if (session / 'stopped').exists() or self.db_warning:
            return
        if (session / 'ready').exists():
            if not self._demo_ready_announced and self._demo_admission_open():
                self._demo_ready_announced = True
                self.events.info('시연 Ready · 작업 접수 가능')
            return
        if not self.robots or any(
            getattr(robot, 'runtime_preflight', None) is None or robot.runtime_preflight.reasons()
            for robot in self.robots.values()
        ):
            return
        if any(not equipment.client.ready() for equipment in self.equipment.items.values()):
            return
        if self.cooperative_client is not None and not self.cooperative_client.server_is_ready():
            return
        (session / 'ready').touch()

    def _apply_demo(self):
        """시연 재고 반영 (명시 요청 때만) · 바뀐 품목마다 이벤트."""
        demo = {item: dict(spec) for item, spec in self.demo_inventory.items()}
        if self.ops.slots:
            for _, item in self.ops.slot_owners.values():
                if item in demo:
                    demo[item]['count'] = max(0, demo[item]['count'] - 1)
        changes = self.inventory.apply_demo(demo)
        for item, old, new in changes:
            self.events.info(f'시연 재고 반영 {item}: {old} → {new}', category='inventory')
        return changes

    @safe
    def on_apply_demo(self, req, res):
        with self.lock:
            changes = self._apply_demo()
        res.success, res.message = True, f'시연 재고 {len(changes)}종 반영'
        return res

    def _on_db_error(self, msg):
        """기록 쓰기 실패 (DB 가 던지지 않고 여기로 알린다). 로그는 매번, 알림 창에는 처음 한 번."""
        self.get_logger().error(msg)
        if not self._db_error_told and getattr(self, 'events', None) is not None:
            self._db_error_told = True
            self.events.error(f'{msg} · 이후 기록이 빠질 수 있음 (관제 · 로봇 동작은 계속)')

    # ── 작업 지시
    @safe
    def on_work_request(self, req, res):
        items = [r.item for r in req.items for _ in range(max(1, r.count))]
        workplace = req.workplace or self.tasks.default_workplace
        if self.ops.slots and any(item in ('toolbox_A', 'toolbox_B') for item in items):
            res.accepted, res.task_id, _, res.message = self.ops.command(
                'REQUEST', workplace, items, list(req.robot_ids))
            return res
        if items == [names.FRONT_BUMPER]:      # 협동은 GUI · 웹(/ops/command)과 같은 접수 · 구역 · 대피 정책
            res.accepted, res.task_id, _, res.message = self.ops.bumper_request(workplace, list(req.robot_ids))
            if not res.accepted:
                self.events.warn(f'작업 거절: {res.message}')
            return res
        bid = bool(getattr(self.mover, 'bid', None)) and len(items) == 1 and not any(req.robot_ids)
        with self.lock:
            off = [r for r in req.robot_ids if r and r not in self.robots]
            err = f'가동 중이 아닌 로봇 지정: {off}' if off else self._validate(items, workplace)
            requirements = []
            if not err:
                requirements = [self.locs['items'][item].get('requires') for item in items]
                for item, rid, requirement in zip(items, req.robot_ids, requirements):
                    if rid and not self.allocator.matches(self.robots[rid], requirement):
                        err = f'{rid} 배정 불가: {item}에 {requirement} 필요'
                        break
            # 조건에 맞는 유휴 로봇이 없으면 입찰하지 않고 own (own 도 못 정하면 아래에서 거절)
            bid = bid and not err and bool(self.mover.eligible(requirements[0]))
            robots = None if err else [] if bid else self.allocator.pick(
                self.robots, len(items), req.robot_ids, requirements)
            if not err and robots is None:
                err = '배정 가능한 로봇 없음 (대기 중 · 배터리 기준 확인)'
            if err:
                res.accepted, res.message = False, err
                self.events.warn(f'작업 거절: {err}')
                return res
            task = self.tasks.create(items, workplace, robots)
            try:                                     # 작업 등록 + 재고 차감 = 한 트랜잭션 (반쪽 기록 없음)
                self.inventory.take_all(items, persist=lambda c: self.db.task_created(task, task.seq, stock=c))
            except Exception:
                self.tasks.discard(task.id)
                raise                                # @safe 가 '관제 내부 오류' 로 거절 응답
            for r in robots:
                r.task_id = task.id
            if bid:
                task.state, task.step = TaskState.ALLOCATING, '외부 배정 중'
                threading.Thread(target=self.mover.run_bid, daemon=True, args=(
                    self, task, lambda rs: ScenarioRunner(self, task, rs).start(),
                    lambda note: ScenarioRunner(self, task, [])._finish(TaskState.CANCELED, note))).start()
                pairs = f'{items[0]} → 외부 배정'
            else:
                ScenarioRunner(self, task, robots).start()
                pairs = ', '.join(f'{i}→{r.id}' for i, r in zip(items, robots))
        res.accepted, res.task_id, res.message = True, task.id, f'{task.id} 접수 · {pairs}'
        self.events.info(res.message, task_id=task.id)
        return res

    def _validate(self, items, workplace, allow_session=False):
        if not items:
            return '품목 없음'
        if names.FRONT_BUMPER in items:                # 한 개 단독 요청은 ops.bumper_request 가 받는다
            return 'front_bumper 한 개 단독 요청만 협동 작업 지원'
        if retail_error := retail_supply.request_error(self, items):
            return retail_error
        known = self.locs['items']
        stock_items = [i for i in items if i in known and known[i].get('supply_skill') == 'stock_pick']
        if stock_items and not self.capabilities.profile.startswith('fake'):
            if len(stock_items) > 1:
                return '재고 박스는 한 요청에 1개만 담을 수 있습니다 (추가 박스는 연속 요청)'
            if any(i not in ('toolbox_A', 'toolbox_B') and i not in stock_items for i in items):
                return '재고 박스는 단독 또는 공구상자(A/B)와만 함께 요청할 수 있습니다'
        stock_profiles = None
        for i in items:
            if i in known and not retail_supply.uses_retail_pickplace(self, i):
                skill = known[i].get('supply_skill')
                if skill and (why := self.capabilities.check_item_supply(known[i], item_id=i)):
                    return why                      # 배정 · 이동 · 재고 차감 전에 거절
                if skill == 'stock_pick' and not self.stock_validation and not self.capabilities.profile.startswith('fake'):
                    if stock_profiles is None:
                        stock_profiles = ConfigLoader().load('manipulation/skills.yaml')['suction_transfers']
                    if not any(stock_profiles.get(rid, {}).get(i, {}).get('arm_path_surveyed') is True
                               for rid in self.robots):
                        return 'UNSUPPORTED: 미검증 흡착 경로는 시뮬레이션 stock_validation이 필요합니다'
        for i in items:
            if i not in known or known[i].get('legacy') or known[i]['pick_from'] == 'workplace':
                return f'요청할 수 없는 품목: {i}'
            requirement = known[i].get('requires')
            if requirement and not any(self.allocator.matches(r, requirement) for r in self.robots.values()):
                label = {'gripper': '그리퍼', 'suction': '흡착'}.get(requirement, requirement)
                return f'{label} 로봇 없음: {i}'
        if workplace not in self.locs['workplaces']:
            return f'없는 작업장: {workplace}'
        mover = getattr(self, 'mover', None)
        if hasattr(mover, 'can_go'):
            work = self.locs['workplaces'][workplace]
            destinations = {work['tray'], *work.get('park', ())}
            for item in items:
                spec = known[item]
                destinations.add(spec['pick_from'])
                if spec.get('return_to'):
                    destinations.add(spec['return_to'])
                if spec.get('return_item'):
                    destinations.add(known[spec['return_item']]['return_to'])
            blocked = sorted(loc for loc in destinations if not mover.can_go(loc))
            if blocked:
                return f'미승인 작업 장소: {", ".join(blocked)}'
        if self.real_mode and i_blocked(self, items, workplace):
            return i_blocked(self, items, workplace)
        busy = self.tasks.active_in(workplace)
        if busy and allow_session:       # 세션: 정비 중(ASSISTING) 작업장에는 추가 요청 허용 · 운반 중이면 대기
            task = self.tasks.get(busy)
            busy = busy if task.state != TaskState.ASSISTING else ''
        if busy:      # 같은 구역 두 건이면 대기 칸 · 트레이를 서로 기다리며 멈춘다 (PR #17 리뷰)
            return f'{workplace} 에 진행 중 작업 {busy} · 정비구역당 1건 (끝난 뒤 요청)'
        lack = self.inventory.lacking(items)
        if lack:
            return f'재고 부족: {lack}'
        if (self.locs.get('scenario') or {}).get('require_vehicle') and not self.equipment.bay_vehicle(workplace):
            return f'{workplace} 에 차량 없음 · 먼저 입고'
        return None

    @safe
    def on_work_done(self, req, res):
        if req.task_id in self.locs['workplaces']:          # 세션 단위 정비 완료 (작업장 ID)
            ok = self.sessions.maintenance_done(req.task_id)
            res.accepted = ok
            res.message = f'{req.task_id} 정비 완료 (정리 대기)' if ok else f'{req.task_id} 세션 없음'
            if ok:
                self.events.info(res.message, category='task')
            return res
        task = self.tasks.get(req.task_id)
        if task is None or task.finished():
            res.accepted, res.message = False, f'진행 중인 작업 아님: {req.task_id}'
            return res
        if task.items == [names.FRONT_BUMPER]:
            res.accepted, res.message = False, '협동 운반은 복귀 후 자동 완료'
            return res
        task.done_event.set()
        if task.state == TaskState.ASSISTING:
            res.message = f'{task.id} 정비 완료 → 회수 시작'
        else:
            res.message = f'{task.id} 정비 완료 접수 (운반이 끝나면 바로 회수 시작)'
        res.accepted = True
        self.events.info(res.message, task_id=task.id)
        return res

    @safe
    def on_task_cancel(self, req, res):
        with self.lock:
            task = self.tasks.get(req.task_id)
            if task is None or task.finished():
                res.accepted, res.message = False, f'진행 중인 작업 아님: {req.task_id}'
                return res
            task.cancel_event.set()
            if task.items == [names.FRONT_BUMPER]:
                res.message = f'{task.id} 취소 요청 · 두 대 정지 확인 대기'
            else:
                for r in self.robots.values():
                    if r.task_id == task.id:
                        r.cancel()
                res.message = f'{task.id} 취소 → 로봇 충전소 복귀'
            res.accepted = True
        self.events.warn(res.message, task_id=task.id)
        return res

    # ── 소환
    @safe
    def on_summon(self, req, res):
        res.accepted, res.message = self.summon(req.robot_id, req.location)
        return res

    def summon(self, robot_id, location):
        """→ (accepted, message). 소환 · OpsCommand SUMMON 공용."""
        r = self.robots.get(robot_id)
        if r is None or location not in self.locs['locations']:
            return False, '로봇 또는 장소 이름 확인'
        if self.real_mode and location in self.provisional:
            return False, f'임시(provisional) 좌표는 real_mode 에서 이동 불가: {location}'
        mover = getattr(self, 'mover', None)
        if hasattr(mover, 'can_go') and not mover.can_go(location):
            return False, '이동 백엔드에서 승인되지 않은 목적지'
        with self.lock:
            if getattr(mover, 'external_traffic', False) and self.estop:
                return False, '비상정지 중 · 해제 후 다시 소환'
            if not r.online():
                return False, f'{r.id} 주행 · 팔 서버 없음 (PC A 에서 안 띄움)'
            runtime = getattr(r, 'runtime_preflight', None)
            if runtime is not None and (reasons := runtime.reasons()):
                return False, 'Runtime Preflight: ' + ', '.join(reasons)
            if not (r.available() or (r.task_id == '' and r.state == RobotState.FAILED)):
                return False, f'{r.id} 작업 중 · 소환 불가'
            block = self.ops.summon_block(r)
            if block:
                return False, block
            if not r.arm_safe:
                self.events.warn('팔 상태 확인 필요였던 로봇을 작업자가 소환 → 확인한 것으로 처리', robot_id=r.id)
                r.arm_safe = True        # 작업자가 장면을 보고 소환 = 팔이 접혀 있음을 확인한 것
            self.ops.release_quarantine(r)
            self.sessions.leave(r) if location == r.home else None
            r.state = RobotState.MOVING
            runner = TimedSummonRunner(self, r, location)      # lock 안에서 생성 (비상정지 순번)
        runner.start()
        self.events.info(f'소환 {r.id} → {location}', robot_id=r.id)
        return True, f'{r.id} → {location}'

    @safe
    def on_ops_command(self, req, res):
        res.accepted, res.task_id, res.code, res.message = self.ops.command(
            req.command, req.workplace, list(req.items), list(req.robot_ids), req.params)
        return res

    @safe
    def on_operator_recovery(self, req, res):
        if len(req.robot_ids) != 1 or len(req.items) != 1:
            res.code, res.message = 'INVALID', '로봇 및 복구 토큰 1개가 필요합니다'
            return res
        res.accepted, res.task_id, res.code, res.message = self.operator_recoveries.decide(
            req.robot_ids[0], req.items[0], req.command, req.params == 'confirmed')
        return res

    def notify_low_stock(self, items):
        """접수로 재고가 min 이하가 되면 알림 (GUI · 웹 로그 · 재고 표시)."""
        for item in set(items):
            spec = self.inventory.items.get(item)
            if spec and spec.get('min', 0) > 0 and spec['count'] <= spec['min']:
                self.events.warn(f'재고 부족 알림: {item} {spec["count"]}개 (최소 {spec["min"]})', category='inventory')

    # ── 재고
    @safe
    def on_inventory_adjust(self, req, res):
        with self.lock:
            if self.ops.slots and req.item in ('toolbox_A', 'toolbox_B'):
                res.accepted, res.message = False, '슬롯 재고는 공급·반납 또는 시연 재고 적용으로 갱신합니다'
                return res
            count = self.inventory.adjust(req.item, req.delta)
        if count is None:
            res.accepted, res.message = False, f'{req.item}: 없는 품목이거나 0 미만'
        else:
            res.accepted, res.count, res.message = True, count, f'{req.item} = {count}'
            self.events.info(f'재고 조정 {req.item} {req.delta:+d} → {count}')
        return res

    # ── 비상정지
    @safe
    def on_estop(self, req, res):
        with self.lock:
            self.estop = bool(req.data)
            if self.estop:
                self.estop_generation += 1
            for r in self.robots.values():
                r.set_estop(self.estop)
            if self.estop:
                demo_stop = self.demo_session is not None and (self.demo_session / 'stopped').exists()
                for task in self.tasks.tasks.values():
                    if (demo_stop or task.items == [names.FRONT_BUMPER]) and not task.finished():
                        task.cancel_event.set()
                self.equipment.estop()
        res.success = True
        res.message = '비상정지' if self.estop else '비상정지 해제'
        self.events.warn(res.message)
        return res

    # ── 장비 (리프트 · 차량)
    @safe
    def on_equipment(self, req, res):
        res.accepted, res.message = self.equipment.command(req.equipment_id, req.operation, req.target)
        if not res.accepted:
            self.events.warn(f'장비 {req.equipment_id} {req.operation} {req.target} 거절 · {res.message}',
                             category='equipment')
        return res


def i_blocked(node, items, workplace):
    """real_mode 에서 작업 경로에 provisional 장소가 있으면 거절 이유."""
    known, work = node.locs['items'], node.locs['workplaces'][workplace]
    places = {work['tray'], *work.get('park', ())}
    for item in items:
        spec = known[item]
        places.add(spec['pick_from'])
        places.add(spec.get('return_to'))
    bad = sorted(p for p in places if p in node.provisional)
    return f'임시(provisional) 좌표는 real_mode 에서 이동 불가: {", ".join(bad)}' if bad else None


def main(backend_factory=None):
    rclpy.init()
    node = ControlNode(backend_factory)
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown(timeout_sec=2.0)                 # 서비스 콜백을 먼저 멈추고
        node.db.close()                              # WAL 을 합치고 닫는다 (남은 작업 스레드의 기록은 무시됨)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
