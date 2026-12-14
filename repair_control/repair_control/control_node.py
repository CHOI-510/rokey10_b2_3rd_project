"""관제 노드 진입점 (PC B).

구성 요소를 조립하고, 외부 인터페이스를 연다.
  서비스  /work/request  /work/done  /work/cancel  /robot/summon  /inventory/adjust  /control/estop
          /equipment/command (리프트 · 지게차 · 차량 수동 조작)
  토픽    /control/status (SystemStatus)
  호출    /robotN/move_to  /robotN/pick_place  /vision/detect  /<장비>/equipment_task
  기록    ~/.ros/repair.db (재고 · 작업 이력 · 알림) — 파라미터 db_path

원칙: 기능 노드끼리는 직접 통신하지 않는다. 모든 흐름은 여기를 거친다.
"""
import functools
import json
import threading
import traceback

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.msg import RobotState, TaskState  # noqa: F401
from repair_interfaces.srv import (EquipmentCommand, IdempotentWorkRequest, InventoryAdjust, Summon,
                                   TaskCancel, WorkDone, WorkRequest)
from std_srvs.srv import SetBool, Trigger

from repair_common import names
from repair_common.config_loader import load_equipment, load_inventory, load_locations, load_robots

from .allocator import Allocator
from .battery_model import BatteryModel
from .clients import DetectClient, RobotHandle
from .equipment import EquipmentClient, EquipmentManager
from repair_database.db import default_path, open_db
from .events import EventLog
from .inventory import Inventory
from .move_backend import make_backend
from .reservations import Reservations
from .scenario_fsm import ScenarioRunner, SummonRunner
from .status_monitor import StatusMonitor
from .task_manager import TaskManager


def safe(handler):
    """서비스 콜백에서 예외가 나도 관제 노드가 죽지 않게: 로그 남기고 거절 응답."""
    @functools.wraps(handler)
    def wrapper(self, req, res):
        try:
            return handler(self, req, res)
        except Exception as ex:
            self.get_logger().error(f'{handler.__name__} 예외: {ex}\n{traceback.format_exc()}')
            for field, value in (('accepted', False), ('success', False), ('message', f'관제 내부 오류: {ex}')):
                if hasattr(res, field):
                    setattr(res, field, value)
            return res
    return wrapper


class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.estop = False

        self._db_error_told = False
        self.db, db_warning = open_db(self.declare_parameter('db_path', default_path()).value,
                                      on_error=self._on_db_error)
        self.events = EventLog(self.get_logger(), self.db)
        self.db_warning = db_warning
        if db_warning:
            self.events.error(db_warning)
        orphans = self.db.abort_unfinished()            # 지난 실행에서 끝나지 않은 작업 → 취소로 닫음
        if orphans:
            self.events.warn(f'관제 재시작 · 미완료 작업 {len(orphans)}건 취소 처리 ({", ".join(orphans)}) · '
                             '트레이 · 로봇 위치 · 재고를 확인하세요')
        self.pick_retry_sec = float(self.declare_parameter('pick_retry_sec', 2.0).value)

        self.locs = load_locations()
        robots_cfg = load_robots()
        # 가동 로봇: PC A 에서 실제로 띄운 로봇만 (pc_a robots:= 와 같은 값) · 비우면 robots.yaml 전부
        active = [s.strip() for s in str(self.declare_parameter('robots', '').value).split(',') if s.strip()]
        unknown = [r for r in active if r not in robots_cfg['robots']]
        if unknown:
            raise RuntimeError(f'robots.yaml 에 없는 로봇: {unknown}')
        self.robots = {rid: RobotHandle(self, rid, rc, self.locs, self.cb)
                       for rid, rc in robots_cfg['robots'].items() if not active or rid in active}
        self.detector = DetectClient(self, self.cb)
        self.tasks = TaskManager(self.locs, start_seq=self.db.next_task_seq())
        self.tasks.restore_history(self.db.tasks(n=self.tasks.KEEP))
        self.allocator = Allocator(robots_cfg['battery']['assign_min'])
        self.battery = BatteryModel(robots_cfg['battery'])
        self.inventory = Inventory(self.db.load_inventory(load_inventory()), on_change=self.db.save_inventory)
        self.reservations = Reservations(self.locs.get('zones'))
        for r in self.robots.values():
            self.reservations.try_acquire(r.home, r.id)
            if db_warning or self.db.path == ':memory:':
                r.restore_arm_hold(None)
        for hold in self.db.arm_holds():
            robot = self.robots.get(hold['robot_id'])
            location = hold['location']
            if location not in self.locs['locations']:
                raise RuntimeError(f"팔 확인 보류 위치를 복원할 수 없음: {hold['robot_id']}")
            if not self.reservations.try_acquire(location, hold['robot_id']):
                raise RuntimeError(f"팔 확인 보류 위치가 이미 점유됨: {location}")
            if robot is not None:
                robot.location = location
                robot.restore_arm_hold(hold['command_id'])
                self.events.warn('이전 팔 명령 종료 및 위치 확인 필요', robot_id=robot.id)
        self.mover = make_backend(self.declare_parameter('move_backend', 'fsm').value, self)
        self.equipment = EquipmentManager(
            self, load_equipment(), lambda eid: EquipmentClient(self, eid, self.cb),
            bays={wp: c['lift'] for wp, c in self.locs['workplaces'].items() if c.get('lift')})
        self.monitor = StatusMonitor(self, self.cb)

        self.create_service(WorkRequest, names.WORK_REQUEST, self.on_work_request, callback_group=self.cb)
        self.create_service(IdempotentWorkRequest, names.WORK_REQUEST_IDEMPOTENT,
                            self.on_idempotent_work_request, callback_group=self.cb)
        self.create_service(WorkDone, names.WORK_DONE, self.on_work_done, callback_group=self.cb)
        self.create_service(TaskCancel, names.TASK_CANCEL, self.on_task_cancel, callback_group=self.cb)
        self.create_service(Summon, names.SUMMON, self.on_summon, callback_group=self.cb)
        self.create_service(InventoryAdjust, names.INVENTORY_ADJUST, self.on_inventory_adjust, callback_group=self.cb)
        self.create_service(SetBool, names.ESTOP, self.on_estop, callback_group=self.cb)
        self.create_service(EquipmentCommand, names.EQUIPMENT_COMMAND, self.on_equipment, callback_group=self.cb)

        for rid in self.robots:
            self.create_service(Trigger, names.ns(rid, names.CONFIRM_ARM_STOPPED),
                                functools.partial(self.on_confirm_arm_stopped, rid), callback_group=self.cb)

        self.events.info(f'관제 시작 · 로봇 {len(self.robots)}대({",".join(self.robots)}) · 장비 {len(self.equipment.items)}대 · '
                         f'이동 {self.mover.name} · DB {self.db.path}')

    def _on_db_error(self, msg):
        """기록 쓰기 실패 (DB 가 던지지 않고 여기로 알린다). 로그는 매번, 알림 창에는 처음 한 번."""
        self.get_logger().error(msg)
        if not self._db_error_told and getattr(self, 'events', None) is not None:
            self._db_error_told = True
            self.events.error(f'{msg} · 이후 기록이 빠질 수 있음 (관제 · 로봇 동작은 계속)')

    # ── 작업 지시
    @safe
    def on_work_request(self, req, res):
        return self._admit_work(req, res)

    @safe
    def on_idempotent_work_request(self, req, res):
        if not req.request_id.strip() or len(req.request_id) > 128:
            res.message = 'request_id는 공백이 아닌 1~128자여야 합니다'
            return res
        if self.db.path == ':memory:' or self.db_warning:
            res.message = '영속 요청 원장 사용 불가'
            return res
        payload = json.dumps([[(row.item, row.count) for row in req.items],
                              req.workplace, list(req.robot_ids)], separators=(',', ':'))
        return self._admit_work(req, res, req.request_id, payload)

    def _admit_work(self, req, res, request_id=None, payload=None):
        with self.lock:
            if request_id is not None:
                existing = self.db.work_request(request_id)
                if existing is not None:
                    if existing['payload'] == payload:
                        res.task_id = existing['task_id'] or ''
                        res.accepted, res.message = bool(res.task_id), existing['message']
                    else:
                        res.message = '같은 request_id에 다른 요청 내용이 등록되어 있습니다'
                    return res
            return self._create_work(req, res, request_id, payload)

    def _create_work(self, req, res, request_id, payload):
        items = [r.item for r in req.items for _ in range(max(1, r.count))]
        workplace = req.workplace or self.tasks.default_workplace
        off = [r for r in req.robot_ids if r and r not in self.robots]
        err = f'가동 중이 아닌 로봇 지정: {off}' if off else self._validate(items, workplace)
        robots = None if err else self.allocator.pick(self.robots, len(items), req.robot_ids)
        if not err and robots is None:
            err = '배정 가능한 로봇 없음 (대기 중 · 배터리 기준 확인)'
        if err:
            if request_id is not None:
                self.db.record_work_request(request_id, payload, err)
            res.accepted, res.message = False, err
            self.events.warn(f'작업 거절: {err}')
            return res
        task = self.tasks.create(items, workplace, robots)
        pairs = ', '.join(f'{i}→{r.id}' for i, r in zip(items, robots))
        message = f'{task.id} 접수 · {pairs}'
        admission = (request_id, payload, message) if request_id is not None else None
        try:
            self.inventory.take_all(items, persist=lambda c: self.db.task_created(
                task, task.seq, stock=c, admission=admission))
        except Exception:
            self.tasks.discard(task.id)
            raise                                # @safe 가 '관제 내부 오류' 로 거절 응답
        for r in robots:
            r.task_id = task.id
        ScenarioRunner(self, task, robots).start()
        res.accepted, res.task_id, res.message = True, task.id, message
        self.events.info(res.message, task_id=task.id)
        return res

    def _validate(self, items, workplace):
        if not items:
            return '품목 없음'
        known = self.locs['items']
        for i in items:
            if i not in known or known[i]['pick_from'] == 'workplace':
                return f'요청할 수 없는 품목: {i}'
        if workplace not in self.locs['workplaces']:
            return f'없는 작업장: {workplace}'
        if hasattr(getattr(self, 'mover', None), 'can_go'):
            work = self.locs['workplaces'][workplace]
            destinations = {work['tray'], *work.get('park', ())}
            for item in items:
                spec = known[item]
                destinations.add(spec['pick_from'])
                if spec.get('return_to'):
                    destinations.add(spec['return_to'])
                if spec.get('return_item'):
                    destinations.add(known[spec['return_item']]['return_to'])
            blocked = sorted(loc for loc in destinations if not self.mover.can_go(loc))
            if blocked:
                return f'L1 graph 미승인 작업 장소: {", ".join(blocked)}'
        busy = self.tasks.active_in(workplace)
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
        task = self.tasks.get(req.task_id)
        if task is None or task.finished():
            res.accepted, res.message = False, f'진행 중인 작업 아님: {req.task_id}'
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
            for r in self.robots.values():
                if r.task_id == task.id:
                    r.cancel()
        res.accepted, res.message = True, f'{task.id} 취소 → 로봇 충전소 복귀'
        self.events.warn(res.message, task_id=task.id)
        return res

    # ── 소환
    @safe
    def on_summon(self, req, res):
        r = self.robots.get(req.robot_id)
        if hasattr(getattr(self, 'mover', None), 'can_go') and not self.mover.can_go(req.location):
            res.accepted, res.message = False, 'L1 graph에서 승인되지 않은 목적지'
            return res
        if r is None or req.location not in self.locs['locations']:
            res.accepted, res.message = False, '로봇 또는 장소 이름 확인'
            return res
        with self.lock:
            if not r.online():
                res.accepted, res.message = False, f'{r.id} 주행 · 팔 서버 없음 (PC A 에서 안 띄움)'
                return res
            if not (r.available() or (r.task_id == '' and r.state == RobotState.FAILED)):
                res.accepted, res.message = False, f'{r.id} 작업 중 · 소환 불가'
                return res
            if not r.arm_safe:
                res.accepted, res.message = False, '팔 정지·접힘과 적재 확인 필요'
                return res
            r.state = RobotState.MOVING
        SummonRunner(self, r, req.location).start()
        res.accepted, res.message = True, f'{r.id} → {req.location}'
        self.events.info(f'소환 {res.message}', robot_id=r.id)
        return res

    @safe
    def on_confirm_arm_stopped(self, robot_id, req, res):
        with self.lock:
            res.success = self.robots[robot_id].confirm_arm_stopped()
        res.message = '운영자 팔 상태 확인 기록' if res.success else '팔 상태 확인 접수 불가'
        if res.success:
            self.events.warn(res.message, robot_id=robot_id)
        return res

    # ── 재고
    @safe
    def on_inventory_adjust(self, req, res):
        with self.lock:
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
        self.estop = bool(req.data)
        for r in self.robots.values():
            r.set_estop(self.estop)
        if self.estop:
            self.equipment.estop()
        res.success = True
        res.message = '비상정지' if self.estop else '비상정지 해제'
        self.events.warn(res.message)
        return res

    # ── 장비 (리프트 · 지게차 · 차량)
    @safe
    def on_equipment(self, req, res):
        with self.lock:
            res.accepted, res.message = self.equipment.command(req.equipment_id, req.operation, req.target)
        if not res.accepted:
            self.events.warn(f'장비 명령 거절: {res.message}')
        return res


def main():
    rclpy.init()
    node = ControlNode()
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
