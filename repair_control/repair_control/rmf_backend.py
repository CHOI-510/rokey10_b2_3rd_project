"""move_backend:=rmf · 목적지 예약(PR #19 인터락)은 관제가 하고, 주행만 Open-RMF 태스크로 맡긴다.

흐름: reservations.go() 로 목적지 예약 → /task_api_requests 에 robot_task_request →
      fleet adapter(repair_rmf 레포)가 /robotN/move_to 호출 → repair_rmf 의 task_state_relay 가
      /repair_rmf/task_states 로 RMF 작업 상태 발행.
성공 = RMF 작업 completed + move_to 실행 중 goal 없음 + 최신 pose 가 목적지.
취소 · 비상정지 · 시간 초과 = RMF cancel + move_to 전체 cancel → 정지가 확인될 때까지 예약 유지.
rmf_task_msgs 는 여기서만 import → RMF 가 없는 PC 에서도 기본(fsm) 빌드 · 실행은 그대로.
"""
import json
import math
import time
import uuid

from repair_common import names
from repair_common.config_loader import location_xyyaw
from repair_interfaces.msg import RobotState

from . import tf_pose
from .reservations import go as reservation_go

TERMINAL = ('completed', 'failed', 'canceled', 'killed')
ARRIVE_TOL_M = 0.2
STILL_TOL_M = 0.02
STILL_TOL_RAD = 0.05
STILL_SEC = 1.0
POSE_FRESH_SEC = 1.5
RESPONSE_SEC = 5.0
STOP_CONFIRM_SEC = 15.0
POLL = 0.1


class RmfIo:
    """ROS 통신만. 테스트에서는 같은 메서드를 가진 가짜로 바꾼다."""

    def __init__(self, node, pose_source='amcl'):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rmf_task_msgs.msg import ApiRequest, ApiResponse
        from std_msgs.msg import String

        self._request_type, self._cancel_type = ApiRequest, CancelGoal
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._responses, self._tasks, self._active, self._poses = {}, {}, {}, {}
        self._cancel = {}
        self._tf = {}
        self._pub = node.create_publisher(ApiRequest, '/task_api_requests', latched)
        node.create_subscription(ApiResponse, '/task_api_responses', self._on_response, latched,
                                 callback_group=node.cb)
        self._states = node.create_subscription(String, '/repair_rmf/task_states', self._on_task, latched,
                                                callback_group=node.cb)
        for rid in node.robots:
            move = names.ns(rid, names.MOVE_TO)
            node.create_subscription(GoalStatusArray, move + '/_action/status',
                                     lambda m, r=rid: self._on_status(r, m), latched, callback_group=node.cb)
            if pose_source == 'tf':                 # 실 AMCL 은 정지 중 pose 를 안 낸다 → TF + freshness
                self._tf[rid] = tf_pose.attach(node, rid, node.cb, require_odom=True)
            else:                                   # Fake: TF 없이 amcl_pose 를 주기 발행
                node.create_subscription(PoseWithCovarianceStamped, names.ns(rid, 'amcl_pose'),
                                         lambda m, r=rid: self._on_pose(r, m), 10, callback_group=node.cb)
            self._cancel[rid] = node.create_client(CancelGoal, move + '/_action/cancel_goal',
                                                   callback_group=node.cb)

    def _on_response(self, msg):
        self._responses[msg.request_id] = json.loads(msg.json_msg)

    def _on_task(self, msg):
        data = json.loads(msg.data)
        self._tasks[data['booking']['id']] = data.get('status', '')

    def _on_status(self, rid, msg):
        self._active[rid] = any(s.status in (1, 2, 3) for s in msg.status_list)   # accepted · executing · canceling

    def _on_pose(self, rid, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._poses[rid] = (p.x, p.y, yaw, time.monotonic())

    def ready(self) -> bool:
        """RMF task API 와 상태 중계가 둘 다 있어야 요청을 보낸다."""
        return self._pub.get_subscription_count() > 0 and self._states.get_publisher_count() > 0

    def send(self, payload: dict) -> str:
        msg = self._request_type()
        msg.request_id = f'repair-control-{uuid.uuid4()}'
        msg.json_msg = json.dumps(payload)
        self._pub.publish(msg)
        return msg.request_id

    def response(self, request_id):
        return self._responses.get(request_id)

    def status(self, task_id) -> str:
        return self._tasks.get(task_id, '')

    def action_active(self, rid) -> bool:
        return self._active.get(rid, False)

    def pose(self, rid):
        """최신 pose (x, y, yaw) · 오래됐거나 없으면 None."""
        if rid in self._tf:
            return self._tf[rid].get()
        p = self._poses.get(rid)
        return p[:3] if p and time.monotonic() - p[3] <= POSE_FRESH_SEC else None

    def moving(self, rid) -> bool:
        """odom 속도 근거 (TF 위치 소스만). amcl(Fake) 은 pose 변화로만 판정."""
        return rid in self._tf and self._tf[rid].moving()

    def cancel_motion(self, rid):
        client = self._cancel.get(rid)
        if client is not None and client.service_is_ready():
            client.call_async(self._cancel_type.Request())   # 빈 요청 = 그 서버의 모든 goal


class Pending(str):
    """응답을 못 받은 RMF 요청 id. task_id 와 구분한다."""


class RmfBackend:
    name = 'rmf'

    def __init__(self, node, io=None):
        self.node = node
        self._unconfirmed = {}             # robot_id → task_id (정지가 확인 안 된 이전 이동)
        self.fleet, self.waypoints, self.timeout = 'repair', {}, 300.0
        source = 'amcl'
        self.allowed_waypoints = None
        try:
            declare = getattr(node, 'declare_parameter', None)
            if declare:
                self.fleet = declare('rmf_fleet', self.fleet).value
                pairs = str(declare('rmf_waypoints', '').value)          # 'charge_B:test_goal,...'
                self.waypoints = dict(p.strip().split(':') for p in pairs.split(',') if p.strip())
                allowed = str(declare('rmf_allowed_waypoints', '').value)
                if allowed:
                    self.allowed_waypoints = set(allowed.split(','))
                    if pairs or not self.allowed_waypoints <= node.locs['locations'].keys():
                        raise ValueError('L1 allowlist requires canonical Common waypoints')
                self.timeout = float(declare('rmf_timeout_sec', self.timeout).value)
                source = declare('rmf_pose_source', source).value
            if source not in ('amcl', 'tf'):
                raise ValueError(f'rmf_pose_source 는 amcl 또는 tf: {source}')
            self.io = io or RmfIo(node, source)
        except Exception as error:         # RMF 메시지 없음 등 → 이동은 전부 거절 (fail-closed)
            self.io = None
            node.events.error(f'move_backend:=rmf 사용 불가: {error}')

    def go(self, robot, loc, check=lambda: None) -> bool:
        if self.io is None:
            self.node.events.error(f'RMF 사용 불가 → {loc} 이동 거절', robot_id=robot.id)
            return False
        if not self.can_go(loc):
            return self._refuse(robot, f'{loc}: L1 graph에서 승인되지 않은 목적지')
        return reservation_go(self.node, robot, loc, check, drive=lambda dest: self._drive(robot, dest, check))

    def can_go(self, loc):
        return self.allowed_waypoints is None or loc in self.allowed_waypoints

    def _refuse(self, robot, why) -> bool:
        self.node.events.error(f'RMF 이동 거절: {why}', robot_id=robot.id, task_id=robot.task_id)
        return False

    def _drive(self, robot, loc, check) -> bool:
        if not self.can_go(loc):
            return self._refuse(robot, f'{loc}: L1 graph에서 승인되지 않은 목적지')
        io, res, rid = self.io, self.node.reservations, robot.id
        check()
        if self.node.estop:
            return False
        if not getattr(robot, 'arm_safe', True):
            return self._refuse(robot, '팔 상태 확인 필요')
        if rid in self._unconfirmed and not self._confirm_stop(robot, self._unconfirmed[rid]):
            return self._refuse(robot, '이전 이동의 정지가 확인되지 않음')
        if not io.ready():
            return self._refuse(robot, 'RMF task API 또는 상태 중계 없음')
        if io.pose(rid) is None:
            return self._refuse(robot, '최신 위치 없음')
        if io.action_active(rid):
            return self._refuse(robot, 'move_to 가 이미 실행 중')
        waypoint = self.waypoints.get(loc, loc)
        yaw = location_xyyaw(self.node.locs, loc)[2]   # 생략하면 RMF 가 도착 방향을 lane 에서 고른다
        told = False
        while not res.start_transit(rid):  # 로봇 동선 구역이 잠겨 있으면 RMF 경로를 확인할 수 없으므로 제자리 대기
            check()
            with self.node.lock:
                if self.node.estop:
                    return False
                robot.state = RobotState.WAITING
            if not told:
                self.node.events.info(f'잠긴 구역 있음 → {loc} RMF 요청 보류', robot_id=rid, task_id=robot.task_id)
                told = True
            time.sleep(POLL)
        task_id, done = None, False
        try:
            payload = {
                'type': 'robot_task_request', 'fleet': self.fleet, 'robot': rid,
                'request': {'category': 'compose', 'description': {
                    'category': 'go_to_place', 'phases': [{'activity': {
                        'category': 'go_to_place', 'description': {'one_of': [{'waypoint': waypoint, 'orientation': yaw}]}}}]}}}
            with self.node.lock:
                if self.node.estop:
                    done = True  # 요청 미발행: 현재 이동 인터락만 정리
                    return False
                robot.state = RobotState.MOVING
                robot.target = loc
                request = io.send(payload)
            reply = self._wait(lambda: io.response(request), RESPONSE_SEC)
            if reply is None:              # 수락 여부를 모름 → 격리
                self._unconfirmed[rid] = Pending(request)    # 늦은 응답이 오면 다음 이동 때 회수
                io.cancel_motion(rid)
                return self._refuse(robot, 'RMF 응답 없음 · 예약 유지')
            if not reply.get('success'):
                done = True
                return self._refuse(robot, f'RMF 가 작업을 거절: {reply.get("errors")}')
            task_id = reply['state']['booking']['id']
            self.node.events.info(f'RMF 작업 {task_id} → {loc}', robot_id=rid, task_id=robot.task_id)
            end = time.monotonic() + self.timeout
            while time.monotonic() < end and not self.node.estop:
                check()                    # 작업 취소면 예외 → finally 에서 정지
                status = io.status(task_id)
                if status in TERMINAL:
                    if status == 'completed' and self._arrived(robot, loc):
                        done = True
                        robot.location = loc
                        return True
                    self.node.events.error(f'RMF 작업 {task_id} {status} · 도착 확인 안 됨', robot_id=rid)
                    break
                time.sleep(POLL)
            return False
        finally:
            robot.target = ''
            if done:
                res.transit.discard(rid)
            elif task_id is not None:
                io.send({'type': 'cancel_task_request', 'task_id': task_id})
                io.cancel_motion(rid)
                if not self._confirm_stop(robot, task_id):
                    self._unconfirmed[rid] = task_id
                    self.node.events.error('정지 미확인 · 예약과 장비 인터락 유지', robot_id=rid)
            elif rid not in self._unconfirmed:
                self._unconfirmed[rid] = None

    def _wait(self, probe, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            value = probe()
            if value is not None:
                return value
            time.sleep(POLL)
        return None

    def _still(self, rid):
        """STILL_SEC 동안 실행 중 goal 이 없고 최신 pose(yaw 포함) · odom 속도가 정지면 그 위치, 아니면 None."""
        moving = getattr(self.io, 'moving', lambda _rid: False)
        start = self.io.pose(rid)
        end = time.monotonic() + STILL_SEC
        while start is not None and time.monotonic() < end:
            time.sleep(POLL)
            now = self.io.pose(rid)
            if (now is None or self.io.action_active(rid) or moving(rid)
                    or math.dist(start[:2], now[:2]) > STILL_TOL_M
                    or (len(start) > 2 and abs(math.remainder(now[2] - start[2], 2 * math.pi)) > STILL_TOL_RAD)):
                return None
        return None if self.io.action_active(rid) else start

    def _arrived(self, robot, loc) -> bool:
        x, y, _ = location_xyyaw(self.node.locs, loc)
        end = time.monotonic() + STOP_CONFIRM_SEC
        while time.monotonic() < end:
            pose = self._still(robot.id)
            if pose is not None and math.dist(pose[:2], (x, y)) <= ARRIVE_TOL_M:
                robot.x, robot.y = pose[:2]
                return True
            time.sleep(POLL)
        return False

    def _release(self, rid):
        self.node.reservations.transit.discard(rid)
        self._unconfirmed.pop(rid, None)
        self.node.events.info('RMF 정지 확인 · 이동 예약 해제', robot_id=rid)

    def _confirm_stop(self, robot, task_id) -> bool:
        """RMF 작업 종결 + move_to 종결 + pose 정지. task_id 를 모르면 (응답 유실) 확인 불가."""
        if task_id is None:
            return False
        if isinstance(task_id, Pending):
            reply = self.io.response(task_id)
            if reply is None:
                return False
            if not reply.get('success'):        # 늦게 온 거절: 작업은 안 생겼다 → 정지만 확인
                if self._still(robot.id) is None:
                    return False
                self._release(robot.id)
                return True
            task_id = reply['state']['booking']['id']
            self._unconfirmed[robot.id] = task_id
            self.io.send({'type': 'cancel_task_request', 'task_id': task_id})
            self.io.cancel_motion(robot.id)
        end = time.monotonic() + STOP_CONFIRM_SEC
        while time.monotonic() < end:
            if self.io.status(task_id) in TERMINAL:
                pose = self._still(robot.id)
                if pose is not None:
                    robot.x, robot.y = pose[:2]
                    self._release(robot.id)
                    return True
            time.sleep(POLL)
        return False
