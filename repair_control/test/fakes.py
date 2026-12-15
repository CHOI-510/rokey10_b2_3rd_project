"""테스트용 가짜 로봇 · 가짜 관제 노드 (ROS 없이 시나리오 로직만 검사)."""
import threading
import time

from repair_interfaces.msg import RobotState

from repair_common.config_loader import load_inventory, load_locations, load_robots
from repair_control.allocator import Allocator
from repair_control.inventory import Inventory
from repair_control.move_backend import ReservationBackend
from repair_control.reservations import Reservations
from repair_control.task_manager import TaskManager


class FakeRobot:
    """RobotHandle 과 같은 모양.
    fail 에 ('move', 장소) · ('pick', 품목) 을 넣으면 그 단계가 실패한다. move_time 으로 이동을 느리게.
    """

    def __init__(self, node, rid, cfg, fail=(), move_time=0.005):
        self.hardware = cfg.get('hardware')
        self.node = node
        self.id = rid
        self.label = cfg['label']
        self.home = cfg['home']
        self.battery = float(cfg['battery'])
        self.state = RobotState.CHARGING
        self.task_id = ''
        self.location = self.home
        self.fail = set(fail)
        self.arm_safe = True
        self.move_time = move_time
        self.log = []
        self._cancel = threading.Event()

    def available(self):
        return self.task_id == '' and self.state in (RobotState.CHARGING, RobotState.WAITING)

    def cancel(self):
        self._cancel.set()

    def move_to(self, loc):
        self.state = RobotState.MOVING
        self._cancel.clear()
        end = time.monotonic() + self.move_time
        while time.monotonic() < end:
            if self._cancel.is_set() or self.node.estop:
                return False
            time.sleep(0.002)
        if self.node.estop:
            return False
        self.log.append(('move', loc))
        if ('move', loc) in self.fail:
            return False
        self.location = loc
        return True

    def pick(self, item, pose):
        self.state = RobotState.PICKING
        self.log.append(('pick', item))
        return ('pick', item) not in self.fail

    def place(self, item, preset):
        self.state = RobotState.PLACING
        self.log.append(('place', item, preset))
        return True


class _Log:
    """EventLog 과 같은 모양 (robot_id · task_id 키워드 허용)."""
    def __init__(self):
        self.lines = []

    def info(self, m, robot_id='', task_id='', category=''):
        self.lines.append(m)

    warn = error = info


class _Detector:
    def __init__(self, fail_items=()):
        self.fail_items = set(fail_items)

    def detect(self, robot_id, item):
        return None if item in self.fail_items else 'POSE'


class FakeNode:
    def __init__(self, fail=None, detect_fail=(), move_time=0.005, db=None):
        fail = fail or {}
        self.locs = load_locations()
        rc = load_robots()
        self.estop = False
        self.pick_retry_sec = 0.01                     # 테스트는 재시도 간격을 짧게
        self.lock = threading.RLock()
        self.robots = {k: FakeRobot(self, k, v, fail.get(k, ()), move_time) for k, v in rc['robots'].items()}
        self.tasks = TaskManager(self.locs, start_seq=db.next_task_seq() if db else 1)
        self.allocator = Allocator(rc['battery']['assign_min'])
        self.db = db
        inv_cfg = db.load_inventory(load_inventory()) if db else load_inventory()
        self.inventory = Inventory(inv_cfg, on_change=db.save_inventory if db else None)
        self.reservations = Reservations()
        for r in self.robots.values():
            self.reservations.try_acquire(r.home, r.id)
        self.mover = ReservationBackend(self)
        self.detector = _Detector(detect_fail)
        self._log = _Log()
        self.events = self._log

    def get_logger(self):
        return self._log


def wait_until(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False
