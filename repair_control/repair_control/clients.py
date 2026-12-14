"""관제가 다른 노드를 부르는 래퍼.

- RobotHandle : 로봇 1대(주행 + 팔 세트). 관제와 배정 로직은 이 단위로만 생각한다.
                나중에 Open-RMF fleet 의 robot 하나와 1:1 대응.
- DetectClient: 비전 서버 1개 (로봇 4대 공용).

모든 호출은 '블로킹'이다. 관제는 MultiThreadedExecutor 로 돌고,
시나리오는 로봇마다 별도 스레드에서 실행되므로 한 로봇이 기다리는 동안
다른 로봇의 결과 수신이 막히지 않는다. (spin_until_future_complete 금지)
"""
import sqlite3
import threading
import time
from uuid import uuid4

from rclpy.action import ActionClient
from repair_interfaces.action import MoveTo, PickPlace
from repair_interfaces.msg import RobotState
from repair_interfaces.srv import Detect

from repair_common import names
from repair_common.config_loader import location_xyyaw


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
        self._move = ActionClient(node, MoveTo, self._move_name, callback_group=cb)
        self._pp = ActionClient(node, PickPlace, self._pp_name, callback_group=cb)
        self._arm_hold = None
        self.arm_payload_unknown = False
        self._goal = None
        self._goal_lock = threading.Lock()
        self._cancel_pending = False      # goal 수락 전에 들어온 취소 · 비상정지 (핸들 받는 즉시 전달)
        self._sending = False             # _run 진행 중일 때만 취소를 기억 (쉬는 로봇의 다음 이동을 막지 않게)
        self.guard = None                 # 시나리오가 넣는 '지금 멈춰야 하나' 확인 (작업 취소 · 비상정지)
        self.arm_safe = True              # 마지막 팔 동작 뒤 팔이 접혀 있다고 확인됐는지 (아니면 주행 금지)
        self.last_message = ''
        self._pre_estop = None

    # ── 상태
    def online(self) -> bool:
        """주행 · 팔 액션 서버가 둘 다 떠 있는지 (꺼진 로봇에 작업을 보내지 않게)."""
        return self._move.server_is_ready() and self._pp.server_is_ready()

    def available(self) -> bool:
        return (self.arm_safe and self.task_id == '' and self.state in (RobotState.CHARGING, RobotState.WAITING)
                and self.online())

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
        return m

    # ── 명령 (블로킹)
    def move_to(self, location: str, timeout: float = 300.0) -> bool:
        if not self.arm_safe:                            # 팔이 펴진 채일 수 있음 → 주행 거부 (작업자 확인 후 소환으로 해제)
            self.node.events.error(f'{location} 이동 거부 · 팔 상태 확인 필요', robot_id=self.id)
            return False
        x, y, yaw = location_xyyaw(self.locs, location)
        goal = MoveTo.Goal()
        goal.x, goal.y, goal.yaw = x, y, yaw
        self.target = location
        self.state = RobotState.MOVING
        ok = self._run(self._move, self._move_name, goal, timeout)
        self.target = ''
        if ok:
            self.location = location
        return ok

    def pick(self, item: str, pose, timeout: float = 120.0) -> bool:
        goal = PickPlace.Goal()
        goal.mode = PickPlace.Goal.PICK
        goal.item = item
        goal.pose = pose
        return self._arm(goal, timeout, state=RobotState.PICKING)

    def place(self, item: str, preset: str, timeout: float = 120.0) -> bool:
        goal = PickPlace.Goal()
        goal.mode = PickPlace.Goal.PLACE
        goal.item = item
        goal.preset = preset
        return self._arm(goal, timeout, state=RobotState.PLACING)

    UNSAFE_ARM = ('stop_unconfirmed', 'stop_home_failed', 'timeout', 'no_result')

    def _arm(self, goal, timeout, state=None) -> bool:
        return self._run(self._pp, self._pp_name, goal, timeout, state=state)

    def restore_arm_hold(self, command_id):
        self._arm_hold = command_id
        self.arm_payload_unknown = True
        self.arm_safe = False
        self.state = RobotState.FAILED

    def _clear_arm_hold(self):
        db = getattr(self.node, 'db', None)
        if db is not None:
            if self._arm_hold:
                if not db.release_arm(self.id, self._arm_hold):
                    return False
            elif any(hold['robot_id'] == self.id for hold in db.arm_holds()):
                return False
        self._arm_hold = None
        self.arm_safe = True
        return True

    def confirm_arm_stopped(self):
        """Call only after local inspection of terminal motion, arm and payload."""
        with self._goal_lock:
            if self._sending or self.task_id or not self.online() or not self._clear_arm_hold():
                return False
            self.arm_payload_unknown = False
            return True

    def cancel(self):
        with self._goal_lock:
            gh = self._goal
            if self._sending:
                self._cancel_pending = True
        if gh is not None:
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

    def _run(self, client, name, goal, timeout, accept_timeout: float = 5.0, *, state=None) -> bool:
        log = self.node.events
        arm = client is self._pp
        with self._goal_lock:
            if self._sending or not self.arm_safe:
                return False
            self._sending, self._cancel_pending = True, False
        self.last_message = 'not_sent'
        guard, task_id = self.guard, self.task_id
        try:
            if self._command_canceled(guard, task_id):
                return False
            if not client.wait_for_server(timeout_sec=3.0):
                log.error(f'{name} 서버 없음', robot_id=self.id)
                return False
            if arm:
                command_id = uuid4().hex
                db = getattr(self.node, 'db', None)
                if db is not None:
                    try:
                        db.claim_arm(self.id, command_id, task_id, self.location)
                    except (sqlite3.Error, ValueError) as error:
                        self.last_message = f'팔 명령 소유권 기록 실패: {error}'
                        self.arm_safe = False
                        return False
                self._arm_hold, self.arm_safe = command_id, False
                if self._command_canceled(guard, task_id):
                    self._clear_arm_hold()  # No goal was sent.
                    return False
                self.arm_payload_unknown = True
            if state is not None:
                self.state = state
            fut = client.send_goal_async(goal)
            gh = wait_future(fut, accept_timeout)
            if gh is None:
                fut.add_done_callback(cancel_late_goal)
                self.last_message = 'accept_unknown'
                log.error(f'{name} 수락 응답 없음 ({accept_timeout:.0f}s) · 늦게 수락되면 취소', robot_id=self.id)
                return False
            if not gh.accepted:
                if arm:
                    if self._clear_arm_hold():
                        self.arm_payload_unknown = False
                log.error(f'{name} goal 거절', robot_id=self.id)
                return False
            with self._goal_lock:
                self._goal = gh
                pending = self._command_canceled(guard, task_id)
            if pending:
                gh.cancel_goal_async()
            # This future belongs to this goal handle (ROS Action UUID) and this Core client.
            res = wait_future(gh.get_result_async(), timeout)
            if res is None:
                log.error(f'{name} 시간 초과 ({timeout:.0f}s) → 취소', robot_id=self.id)
                gh.cancel_goal_async()
                self.last_message = 'no_result'
                return False
            with self._goal_lock:
                self.last_message = getattr(res.result, 'message', '') or ''
                canceled = self._command_canceled(guard, task_id)
                # ROS GoalStatus: SUCCEEDED=4, CANCELED=5, ABORTED=6.
                status = getattr(res, 'status', None)
                succeeded = bool(res.result.success) and status in (None, 4)
                if arm:
                    stopped = not res.result.success and self.last_message == 'stopped' and status in (None, 5, 6)
                    known = (not canceled and status in (None, 4, 6)
                             and self.last_message not in self.UNSAFE_ARM)
                    if stopped or known:
                        if not self._clear_arm_hold():
                            return False
                        self.arm_payload_unknown = canceled or stopped
                    else:
                        return False
                return succeeded and not canceled
        finally:
            with self._goal_lock:
                self._goal = None
                self._sending = self._cancel_pending = False
            if arm and not self.arm_safe:
                log.error(f'팔 상태 확인 필요 ({self.last_message}) · 명령 및 주행 보류', robot_id=self.id)

    def _command_canceled(self, guard, task_id):
        return (self._cancel_pending or self.task_id != task_id or getattr(self.node, 'estop', False)
                or (guard is not None and guard()))


class DetectClient:
    def __init__(self, node, cb):
        self.node = node
        self.cli = node.create_client(Detect, names.DETECT, callback_group=cb)

    def detect(self, robot_id: str, item: str, timeout: float = 10.0):
        """성공하면 PoseStamped (robotN/base_link 기준), 실패하면 None."""
        if not self.cli.wait_for_service(timeout_sec=3.0):
            self.node.events.error(f'{names.DETECT} 서버 없음', robot_id=robot_id)
            return None
        req = Detect.Request()
        req.robot_id = robot_id
        req.item = item
        res = wait_future(self.cli.call_async(req), timeout)
        if res is None or not res.success:
            return None
        return res.pose
