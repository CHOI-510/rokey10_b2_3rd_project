"""테스트용 가짜 로봇 · 가짜 관제 노드 (ROS 없이 시나리오 로직만 검사)."""
import threading
import time

from repair_interfaces.msg import RobotState

from repair_common.config_loader import load_capabilities, load_inventory, load_locations, load_cooperative_policy, load_robots
from repair_control.allocator import Allocator
from repair_control.capabilities import Capabilities
from repair_control.evacuation import Evacuation
from repair_control.inventory import Inventory
from repair_control.move_backend import ReservationBackend
from repair_control.ops import Ops, SessionManager
from repair_control.reservations import Reservations
from repair_control.task_manager import TaskManager


def historical_inventory():
    cfg = load_inventory()
    cfg['inventory'].update({
        'part_A': {'location': 'stock', 'count': 5, 'min': 2},
        'driver': {'location': 'tool_rack', 'count': 2, 'min': 1},
        'wrench': {'location': 'tool_rack', 'count': 2, 'min': 1},
        'socket_wrench': {'location': 'tool_rack', 'count': 2, 'min': 1},
    })
    return cfg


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
        self.control_override = ''
        self.yield_req = False
        self.in_step = False
        self.holding = ''
        self.last_message = ''
        self.role = ''
        self.session_id = ''
        self.script = {}                 # skill → [(code, items, stopped)] 순서대로 소비
        self.move_time = move_time
        self.log = []
        self._cancel = threading.Event()

    def available(self):
        return self.task_id == '' and self.state in (RobotState.CHARGING, RobotState.WAITING) and not self.yield_req

    def cancel(self):
        self._cancel.set()

    def move_to(self, loc):
        if self.control_override in ('MANIPULATION', 'QUARANTINED'):
            return False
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

    def pick(self, item, pose, *, toolbox_slot=None, retail=False):
        self.state = RobotState.PICKING
        self.log.append(('pick', item, toolbox_slot) if toolbox_slot else ('pick', item))
        return ('pick', item) not in self.fail

    def manip(self, skill, item='', location='', params='', task_id=''):
        self.log.append(('manip', skill, item, location))
        queue = self.script.get(skill)
        code, items, stopped = queue.pop(0) if queue else ('NO_ITEMS' if skill == 'table_scan' else 'OK', [], True)
        self.arm_safe = stopped
        return code, items, stopped, ''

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
        self.retail_top_calls = []

    def detect(self, robot_id, item, *, retail_top=False, workbench_toolbox=False):
        if retail_top:
            self.retail_top_calls.append(item)
        return None if item in self.fail_items else 'POSE'


class FakeNode:
    def __init__(self, fail=None, detect_fail=(), move_time=0.005, db=None, profile='real'):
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
        inv_cfg = db.load_inventory(historical_inventory()) if db else historical_inventory()
        self.inventory = Inventory(inv_cfg, on_change=db.save_inventory if db else None)
        self.reservations = Reservations(self.locs.get('zones'))     # ControlNode 와 같은 구역 잠금
        for r in self.robots.values():
            self.reservations.try_acquire(r.home, r.id)
        self.mover = ReservationBackend(self)
        self.detector = _Detector(detect_fail)
        self.capabilities = Capabilities(load_capabilities(), profile)
        self.battery_safe_min = 0.0
        self.table_retry_sec = 0.01
        self.sessions = SessionManager(self)
        self.policy = load_cooperative_policy()
        self.ops = Ops(self)
        self.evac = Evacuation(self)
        self._log = _Log()
        self.events = self._log

    def _validate(self, items, workplace, allow_session=False):
        """ControlNode._validate 의 시험용 축소판 (능력 · 재고 · 작업장)."""
        known = self.locs['items']
        for i in items:
            if i not in known:
                return f'요청할 수 없는 품목: {i}'
            why = self.capabilities.check_item_supply(known[i]) if known[i].get('supply_skill') else None
            if why:
                return why
        lack = self.inventory.lacking(items)
        return f'재고 부족: {lack}' if lack else None

    def notify_low_stock(self, items):
        pass

    def get_logger(self):
        return self._log


def wait_until(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False
