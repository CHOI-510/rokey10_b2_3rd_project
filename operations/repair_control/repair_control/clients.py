"""관제가 다른 노드를 부르는 래퍼.

- RobotHandle : 로봇 1대(주행 + 팔 세트). 관제와 배정 로직은 이 단위로만 생각한다.
                나중에 Open-RMF fleet 의 robot 하나와 1:1 대응.
- DetectClient: 비전 서버 1개 (로봇 4대 공용).

모든 호출은 '블로킹'이다. 관제는 MultiThreadedExecutor 로 돌고,
시나리오는 로봇마다 별도 스레드에서 실행되므로 한 로봇이 기다리는 동안
다른 로봇의 결과 수신이 막히지 않는다. (spin_until_future_complete 금지)
"""
import threading
import time

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from repair_interfaces.action import ManipTask, MoveTo, PickPlace
from repair_interfaces.msg import RobotState
from repair_interfaces.srv import Detect

from repair_common import names
from repair_common.config_loader import load_timing, location_xyyaw


def cancel_late_goal(fut):
    """수락 응답을 포기한 goal 이 나중에라도 수락되면 바로 취소 (로봇 · 장비가 혼자 움직이지 않게)."""
    try:
        gh = fut.result()
    except Exception:
        return
    if gh is not None and getattr(gh, 'accepted', False):
        gh.cancel_goal_async()


def wait_future(future, timeout: float):
    """executor 가 다른 스레드에서 돌고 있다는 가정 하에 future 완료를 기다린다."""
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > end:
            return None
        time.sleep(0.02)
    return future.result()


class RobotHandle:
    def __init__(self, node, robot_id: str, cfg: dict, locs: dict, cb):
        self.node = node
        self.id = robot_id
        self.hardware = cfg.get('hardware')
        self.label = cfg.get('label', robot_id)
        self.home = cfg['home']
        self.battery = float(cfg.get('battery', 100.0))
        self.locs = locs

        self.state = RobotState.CHARGING
        self.task_id = ''
        self.location = self.home      # 마지막 도착 장소
        self.target = ''               # 이동 중 목적지
        self.x, self.y, self.yaw = location_xyyaw(locs, self.home)

        self._move_name = names.ns(robot_id, names.MOVE_TO)
        self._pp_name = names.ns(robot_id, names.PICK_PLACE)
        self._manip_name = names.ns(robot_id, names.MANIP_TASK)
        self._manip = ActionClient(node, ManipTask, self._manip_name, callback_group=cb)
        self.last_result = None
        self._move = ActionClient(node, MoveTo, self._move_name, callback_group=cb)
        self._pp = ActionClient(node, PickPlace, self._pp_name, callback_group=cb)
        self._goal = None
        self._goal_lock = threading.Lock()
        self._cancel_pending = False      # goal 수락 전에 들어온 취소 · 비상정지 (핸들 받는 즉시 전달)
        self._sending = False             # _run 진행 중일 때만 취소를 기억 (쉬는 로봇의 다음 이동을 막지 않게)
        self.guard = None                 # 시나리오가 넣는 '지금 멈춰야 하나' 확인 (작업 취소 · 비상정지)
        self.runtime_preflight = None
        self.arm_safe = True              # 마지막 팔 동작 뒤 팔이 접혀 있다고 확인됐는지 (아니면 주행 금지)
        self.last_message = ''
        self.vehicle_preempted = False
        self.recovery_terminal = False
        self._pre_estop = None
        self.control_override = ''     # QUARANTINED | COOPERATIVE … (관제가 명시한 제어권 · 비면 상태에서 유도)
        self.role = ''
        self.session_id = ''
        self.yield_req = False         # 자동 대피 요청 (작업 스레드는 다음 단계 경계에서 멈춘다)
        self.in_step = False           # 작업 단계 실행 중
        self.holding = ''              # 물체 · 보닛을 잡고 있음 (대피 · 강제 이동 금지)

    # ── 상태
    def online(self) -> bool:
        """주행 · 팔 액션 서버가 둘 다 떠 있는지 (꺼진 로봇에 작업을 보내지 않게)."""
        return self._move.server_is_ready() and self._pp.server_is_ready()

    def available(self) -> bool:
        return (self.task_id == '' and self.state in (RobotState.CHARGING, RobotState.WAITING)
                and not self.yield_req and self.online()
                and (getattr(self, 'runtime_preflight', None) is None or not self.runtime_preflight.reasons()))

    def to_msg(self) -> RobotState:
        m = RobotState()
        m.robot_id = self.id
        m.state = self.state
        if self.state != RobotState.ESTOP and not self.online():
            m.state = RobotState.OFFLINE                 # 표시만 · 내부 state 는 그대로 (다시 뜨면 원래 상태로 보임)
        m.battery = float(self.battery)
        m.x, m.y, m.yaw = float(self.x), float(self.y), float(self.yaw)
        m.location = self.location
        m.task_id = self.task_id
        m.hardware = self.hardware or ''
        m.control = self.control()
        m.camera = self.camera()
        m.role, m.session_id = self.role, self.session_id
        return m

    MANIP_STATES = (RobotState.DETECTING, RobotState.PICKING, RobotState.PLACING)

    def control(self) -> str:
        """제어권: 베이스(NAVIGATION) · 팔(MANIPULATION) · 협동 · 정지 · 격리."""
        if self.control_override:
            return self.control_override
        if self.state in (RobotState.ESTOP, RobotState.FAILED):
            return 'STOPPED'
        return 'MANIPULATION' if self.state in self.MANIP_STATES else 'NAVIGATION'

    def camera(self) -> str:
        """화면에 보여줄 카메라 (대역폭: 이동=주행 카메라, 팔 작업=손목, 그 밖은 끔)."""
        if self.state == RobotState.MOVING:
            return 'nav_cam'
        return 'wrist_cam' if self.state in self.MANIP_STATES else ''

    # ── 명령 (블로킹)
    def move_to(self, location: str, timeout: float | None = None) -> bool:
        return self.move_to_pose(location, location_xyyaw(self.locs, location), timeout)

    def move_to_pose(self, location: str, pose, timeout: float | None = None, *, mode: str = '') -> bool:
        # The caller must hold the reservation for this pose's operating area.
        if timeout is None:
            timeout = float(load_timing()['move_to']['control_s'])
        self.last_message = 'not_sent'
        if self.control_override in ('MANIPULATION', 'QUARANTINED'):    # 베이스 명령 상호 배제
            self.node.events.error(f'{location} 이동 거부 · 제어권 {self.control_override}', robot_id=self.id,
                                   category='control')
            return False
        if not self.arm_safe:                            # 팔이 펴진 채일 수 있음 → 주행 거부 (작업자 확인 후 소환으로 해제)
            self.node.events.error(f'{location} 이동 거부 · 팔 상태 확인 필요', robot_id=self.id)
            return False
        x, y, yaw = pose
        goal = MoveTo.Goal()
        goal.x, goal.y, goal.yaw = x, y, yaw
        if mode:
            goal.mode = mode
        self.target = location
        self.state = RobotState.MOVING
        ok = self._run(self._move, self._move_name, goal, timeout)
        self.target = ''
        if ok:
            self.location = location
        if self.runtime_preflight is not None and hasattr(self.runtime_preflight, 'refresh_drive_ready'):
            self.runtime_preflight.refresh_drive_ready()
        return ok

    def pick(self, item: str, pose, timeout: float | None = None, *, toolbox_approach=False, toolbox_batch=False, toolbox_slot=None, retail=False) -> bool:
        if timeout is None:
            timeout = float(load_timing()['pick_place']['control_s'])
        goal = PickPlace.Goal()
        goal.mode = PickPlace.Goal.PICK
        goal.item = item
        goal.pose = pose
        if toolbox_slot:
            preset = 'toolbox_slot_approach' if toolbox_approach else 'toolbox_slot'
            goal.preset = f'{preset}:{toolbox_slot}'
        elif toolbox_approach:
            goal.preset = "toolbox_approach"
        elif toolbox_batch:
            goal.preset = "toolbox_batch_pick"
        elif retail:
            goal.preset = "retail_pick"
        self.state = RobotState.PICKING
        return self._arm(goal, timeout)

    def place(self, item: str, preset: str, timeout: float | None = None) -> bool:
        if timeout is None:
            timeout = float(load_timing()['pick_place']['control_s'])
        goal = PickPlace.Goal()
        goal.mode = PickPlace.Goal.PLACE
        goal.item = item
        goal.preset = preset
        self.state = RobotState.PLACING
        return self._arm(goal, timeout)

    STATE_OF_SKILL = {'table_scan': RobotState.DETECTING, 'rack_pick': RobotState.PICKING,
                      'shelf_search_pick': RobotState.PICKING, 'stock_pick': RobotState.PICKING}

    def manip(self, skill: str, item: str = '', location: str = '', params: str = '', task_id: str = '',
              timeout: float | None = None):
        """ManipTask 1건 (블로킹) → (code, items, stopped, message). 서버가 없으면 UNSUPPORTED (움직이지 않음)."""
        if timeout is None:
            timeout = float(load_timing()['pick_place']['control_s'])
        if not self._manip.server_is_ready():
            return 'UNSUPPORTED', [], True, 'manip_task 서버 없음'
        goal = ManipTask.Goal(task_id=task_id, skill=skill, item=item, location=location, params=params)
        self.state = self.STATE_OF_SKILL.get(skill, RobotState.PLACING)
        self.last_result = None
        ok = self._run(self._manip, self._manip_name, goal, timeout)
        r = self.last_result
        if r is None:                                   # 응답 없음 · 시간 초과 → 팔 상태 불확실
            self.arm_safe = False
            return 'FAILED', [], False, self.last_message or 'no_result'
        code = r.code if r.code in ('OK', 'NOT_FOUND', 'TABLE_FULL', 'NO_ITEMS', 'UNSUPPORTED', 'CANCELED') else (
            'OK' if ok else 'FAILED')
        # 성공이어도 실행부가 안전 자세 · 정지를 확인(stopped)해야 주행 허용. manip_task_server 는 정상 완료 시
        # stopped=True 를, 홈 복귀 실패 · 정지 미확인이면 False 를 채운다 (docs/INTERFACES.md ManipTask).
        self.arm_safe = bool(r.stopped)
        return code, list(r.items), bool(r.stopped), r.message

    UNSAFE_ARM = ('stop_unconfirmed', 'stop_home_failed', 'home_failed', 'timeout', 'no_result')

    @classmethod
    def arm_uncertain(cls, message: str) -> bool:
        """실패 이유로 보아 팔 · 물체 상태를 알 수 없는지 (Isaac 의 timeout_<단계> · <...>_unverifiable 포함)."""
        return (message in cls.UNSAFE_ARM or message.startswith('timeout_')
                or message.endswith(('_unverifiable', '_unconfirmed')))

    def _arm(self, goal, timeout) -> bool:
        ok = self._run(self._pp, self._pp_name, goal, timeout)
        self.arm_safe = ok or not self.arm_uncertain(self.last_message)
        if not self.arm_safe:
            self.node.events.error(f'팔 상태 확인 필요 ({self.last_message}) · 주행 안 함', robot_id=self.id)
        return ok

    def recovery_idle(self):
        with self._goal_lock:
            return not self._sending and self._goal is None

    def preempt_for_vehicle(self):
        """차량 동선 진입 직전 안전 정지를 위해 현재 주행을 일시 중단 표시 후 취소."""
        self.vehicle_preempted = True
        self.cancel()

    def cancel(self):
        with self._goal_lock:
            gh = self._goal
            if gh is None:                # 수락 전 → 기억했다가 수락되는 순간 취소 (보내는 중일 때만)
                if self._sending:
                    self._cancel_pending = True
                return
        gh.cancel_goal_async()

    def set_estop(self, on: bool):
        if on:
            if self.state != RobotState.ESTOP:
                self._pre_estop = self.state
            self.state = RobotState.ESTOP
            self.cancel()
        elif self.state == RobotState.ESTOP:
            self.state = self._pre_estop if self._pre_estop is not None else RobotState.CHARGING

    def set_idle_after_transport(self, idle):
        if self.state == RobotState.ESTOP:
            self._pre_estop = idle
        else:
            self.state = idle

    def _run(self, client, name, goal, timeout, accept_timeout: float | None = None) -> bool:
        if accept_timeout is None:
            accept_timeout = float(load_timing()['move_to']['accept_s'])
        log = self.node.events
        with self._goal_lock:
            self._sending, self._cancel_pending = True, False
        self.last_message = 'not_sent'
        self.vehicle_preempted = False
        self.recovery_terminal = False
        # 위 줄 '전에' 들어온 취소 · 비상정지는 cancel() 이 무시했으므로 여기서 직접 확인.
        # (관제는 취소 플래그 · estop 을 먼저 세우고 cancel() 을 부른다 → 둘 중 하나에서 반드시 잡힘)
        guard = self.guard
        if getattr(self.node, 'estop', False) or (guard is not None and guard()):
            with self._goal_lock:
                self._sending = self._cancel_pending = False
            return False
        try:
            if not client.wait_for_server(timeout_sec=3.0):
                log.error(f'{name} 서버 없음', robot_id=self.id)
                return False
            fut = client.send_goal_async(goal)
            gh = wait_future(fut, accept_timeout)
            if gh is None:
                fut.add_done_callback(cancel_late_goal)
                self.last_message = 'goal_accept_unconfirmed'
                log.error(f'{name} 수락 응답 없음 ({accept_timeout:.0f}s) · 늦게 수락되면 취소', robot_id=self.id)
                return False
            if not gh.accepted:
                log.error(f'{name} goal 거절', robot_id=self.id)
                return False
            with self._goal_lock:
                self._goal = gh
                pending = self._cancel_pending
            if pending:
                gh.cancel_goal_async()
            res = wait_future(gh.get_result_async(), timeout)
            if res is None:
                log.error(f'{name} 시간 초과 ({timeout:.0f}s) → 취소', robot_id=self.id)
                gh.cancel_goal_async()
                self.last_message = 'no_result'
                return False
            self.last_result = res.result
            self.last_message = getattr(res.result, 'message', '') or ''
            if pending and res.result.success:
                self.last_message = 'cancel_outcome_unconfirmed'
                return False
            self.recovery_terminal = (
                client in (self._pp, self._manip)
                and res.status == GoalStatus.STATUS_ABORTED and not res.result.success
                and not self.arm_uncertain(self.last_message)
                and not self.last_message.startswith(('busy', 'unsupported', 'stopped', 'canceled', 'goal_'))
                and 'unavailable' not in self.last_message
            )
            return bool(res.result.success) and not pending
        finally:
            with self._goal_lock:
                self._goal = None
                self._sending = self._cancel_pending = False


class DetectClient:
    def __init__(self, node, cb):
        self.node = node
        self.cli = node.create_client(Detect, names.DETECT, callback_group=cb)

        self.workbench_toolbox = node.create_client(Detect, names.DETECT_WORKBENCH_TOOLBOX, callback_group=cb)
        self.retail_top = node.create_client(Detect, names.DETECT_RETAIL_TOP, callback_group=cb)

    def detect(self, robot_id: str, item: str, timeout: float | None = None, *, workbench_toolbox=False, retail_top=False):
        """성공하면 PoseStamped (robotN/base_link 기준), 실패하면 None.

        timeout 은 detect_server 의 snapshot_timeout + 관측 자세 이동보다 길어야 한다."""
        if timeout is None:
            timeout = float(load_timing()['detect']['control_default_s'])
        cli = self.retail_top if retail_top else self.workbench_toolbox if workbench_toolbox else self.cli
        robot = self.node.robots.get(robot_id)
        if robot is not None:
            robot.recovery_terminal = False
        if not cli.wait_for_service(timeout_sec=3.0):
            self.node.events.error(f'{cli.srv_name} 서버 없음', robot_id=robot_id)
            return None
        req = Detect.Request()
        req.robot_id = robot_id
        req.item = item
        res = wait_future(cli.call_async(req), timeout)
        if res is None or not res.success:
            if robot is not None and res is not None:
                robot.recovery_terminal = True
                robot.last_message = '객체 검출 실패 응답'
            return None
        return res.pose
