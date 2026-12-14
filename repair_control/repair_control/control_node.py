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
