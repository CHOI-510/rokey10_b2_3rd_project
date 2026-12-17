"""move_backend:=rmf · 목적지 예약(PR #19 인터락)은 관제가 하고, 주행만 Open-RMF 태스크로 맡긴다.

흐름: reservations.go() 로 목적지 예약 → /task_api_requests 에 robot_task_request →
      fleet adapter(repair_rmf 레포)가 /robotN/move_to 호출 → repair_rmf 의 task_state_relay 가
      /repair_rmf/task_states 로 RMF 작업 상태 발행.
성공 = RMF 작업 completed + move_to 실행 중 goal 없음 + 최신 pose 가 목적지.
취소 · 비상정지 · 시간 초과 = RMF cancel + move_to 전체 cancel → 정지가 확인될 때까지 예약 유지.
요청은 보내기 전에 원장(repair_openrmf.request_ledger)에 남긴다. 관제를 다시 켰을 때 닫히지 않은 요청이 있으면
그 로봇은 transit · 목적지 예약을 다시 잡고, 취소를 보낸 뒤 종결 · 정지 확인 전에는 새 요청을 보내지 않는다.
원장 밖에서 같은 id 를 다시 publish 하면 RMF 가 또 실행한다. DDS 발행은 막을 수 없어, 끝난 booking 이 다시 시작되면
감지해 취소하고 정지 확인까지 모든 RMF 이동 · 동선 구역 잠금을 보류한다 (사후 차단).
rmf_task_msgs 는 여기서만 import → RMF 가 없는 PC 에서도 기본(reservations) 빌드 · 실행은 그대로.
교통 조율 방식은 rmf_transit_mode:=standard 하나다 (표준 Schedule · 두 로봇 동시 이동).
"""
import fcntl
import json
import math
import os
import threading
import time
import uuid
from threading import Lock

from repair_common import names
from repair_common.config_loader import location_xyyaw
from .config import load_policy
from repair_openrmf.request_ledger import RequestLedger
from repair_interfaces.msg import RobotState

from . import tf_pose
from .bidding import run_bid
from repair_control.allocator import Allocator
from repair_control.reservations import go as reservation_go

TERMINAL = ('completed', 'failed', 'canceled', 'killed')
ARRIVE_TOL_M = 0.2
STILL_TOL_M = 0.02
STILL_TOL_RAD = 0.05
STILL_SEC = 1.0
POSE_FRESH_SEC = 1.5
RESPONSE_SEC = 5.0
STOP_CONFIRM_SEC = 15.0
POLL = 0.1
ORPHAN_WAIT_SEC = 30.0
ELIGIBLE_SETTLE_SEC = 0.5      # L3-B: 참가 목록 변경 → adapter commission 반영 대기 (adapter tick 0.1 s)
COOP_LANE_ACK_SEC = 5.0     # L3-C: 협동 구역 잠금 후 RMF lane 닫힘 확인을 기다리는 최대 시간


def label_of(wire_id) -> str:
    return f'l3-idem-{wire_id}'


def _accepted_booking(reply):
    booking = ((reply.get('state') or {}).get('booking') or {}).get('id')
    return booking if reply.get('success') is True and isinstance(booking, str) and booking else None


class RmfIo:
    """ROS 통신만. 테스트에서는 같은 메서드를 가진 가짜로 바꾼다."""

    def __init__(self, node, pose_source='amcl'):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rmf_task_msgs.msg import ApiRequest, ApiResponse
        from std_msgs.msg import String

        self._node = node
        self._request_type, self._cancel_type = ApiRequest, CancelGoal
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._responses, self._tasks, self._active, self._poses = {}, {}, {}, {}
        self._goal_status = {}
        self._labels, self._finished = {}, {}
        self._assigned = {}               # L3-B: booking → RMF 가 배정한 로봇 (task_state assigned_to.name)
        self.on_replay = None             # f(booking_id): 끝난 booking 이 다시 시작됨
        self._cancel = {}
        self._tf = {}
        self._zone_lock = Lock()
        self._zone_sent, self._zone_acked = 0, 0
        self._zone_pub = None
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
    # ── L3-B: RMF Dispatcher 입찰 참가 로봇 (repair_rmf adapter accept_dispatched_tasks)
    def assigned(self, task_id):
        return self._assigned.get(task_id)

    def enable_dispatch(self):
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        self._eligible_type, self._eligible_seq = String, int(time.time() * 1000)
        self._eligible_pub = self._node.create_publisher(
            String, '/repair_rmf/dispatch_eligible', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def publish_eligible(self, robots):
        self._eligible_seq += 1
        self._eligible_pub.publish(self._eligible_type(data=json.dumps({'seq': self._eligible_seq, 'eligible': robots})))

    # ── L3-A: 장비 구역 잠금 → repair_rmf adapter 의 lane closure
    def enable_zone_lanes(self):
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        self._String = String
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._zone_seq = int(time.time() * 1000)          # 관제를 다시 켜도 줄지 않게
        self._zone_pub = self._node.create_publisher(String, '/repair_rmf/zone_locks', latched)
        self._node.create_subscription(String, '/repair_rmf/lane_ack', self._on_lane_ack, latched,
                                       callback_group=self._node.cb)

    def publish_zones(self, zones: dict):
        """지금 잠긴 구역 전체 스냅샷 {구역: 장비} 을 보낸다 (adapter 는 마지막 스냅샷 기준으로 lane 을 닫고 연다)."""
        with self._zone_lock:
            self._zone_seq += 1
            self._zone_sent = self._zone_seq
            self._zone_pub.publish(self._String(data=json.dumps({'seq': self._zone_seq, 'zones': dict(zones)})))

    def _on_lane_ack(self, msg):
        try:
            seq = int(json.loads(msg.data)['seq'])
        except (ValueError, KeyError, TypeError):
            return
        with self._zone_lock:
            self._zone_acked = max(self._zone_acked, seq)

    def lanes_synced(self) -> bool:
        with self._zone_lock:
            return self._zone_sent > 0 and self._zone_acked >= self._zone_sent

    def standard_traffic_ready(self):
        return (self._node.count_publishers('/rmf_traffic/schedule_startup') == 1
                and all(client.service_is_ready()
                        and self._node.count_publishers(names.ns(rid, names.MOVE_TO) + '/_action/status') == 1
                        for rid, client in self._cancel.items()))

    def _on_response(self, msg):
        self._responses[msg.request_id] = json.loads(msg.json_msg)

    def _on_task(self, msg):
        data = json.loads(msg.data)
        task_id, status = data['booking']['id'], data.get('status', '')
        self._tasks[task_id] = status
        self._labels[task_id] = data['booking'].get('labels') or []
        who = (data.get('assigned_to') or {}).get('name')
        if who:
            self._assigned[task_id] = who
        start = data.get('unix_millis_start_time') or 0
        if status in TERMINAL:
            self._finished[task_id] = max(start, self._finished.get(task_id, 0))
        elif status and task_id in self._finished and start > self._finished[task_id] and self.on_replay:
            self.on_replay(task_id)       # 시작 시각이 더 새로운 실행 = 늦게 온 옛 상태가 아니라 재실행
    def _on_status(self, rid, msg):
        goals = self._goal_status.setdefault(rid, {})
        for status in msg.status_list:
            token = bytes(status.goal_info.goal_id.uuid)
            prior = goals.get(token, 0)
            if prior < 4 and status.status in (1, 2, 3, 4, 5, 6):
                goals[token] = max(prior, status.status)
        # Status arrays can omit goals. Only this UUID's terminal state clears it.
        self._active[rid] = any(phase in (1, 2, 3) for phase in goals.values())

    def _on_pose(self, rid, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._poses[rid] = (p.x, p.y, yaw, time.monotonic())

    def ready(self) -> bool:
        """RMF task API 와 상태 중계가 둘 다 있어야 요청을 보낸다."""
        return self._pub.get_subscription_count() > 0 and self._states.get_publisher_count() > 0

    def labeled(self, task_id, label) -> bool:
        return label in self._labels.get(task_id, ())

    def send(self, payload: dict, request_id: str = None) -> str:
        msg = self._request_type()
        msg.request_id = request_id or f'repair-control-{uuid.uuid4()}'
        msg.json_msg = json.dumps(payload)
        self._pub.publish(msg)
        return msg.request_id

    def response(self, request_id):
        return self._responses.get(request_id)

    def status(self, task_id) -> str:
        return self._tasks.get(task_id, '')

    def action_active(self, rid) -> bool:
        return self._active.get(rid, False)

    def motion_known(self, rid):
        client = self._cancel.get(rid)
        return rid in self._active and client is not None and client.service_is_ready()

    def pose(self, rid):
        """최신 pose (x, y, yaw) · 오래됐거나 없으면 None."""
        if rid in self._tf:
            return self._tf[rid].get()
        p = self._poses.get(rid)
        return p[:3] if p and time.monotonic() - p[3] <= POSE_FRESH_SEC else None

    def pose_diagnostic(self, rid):
        """Describe why an RMF pose is unavailable without changing its safety gate."""
        state = self._tf.get(rid)
        if state is not None:
            d = state.diagnostics()
            return (f"{d['reason'] or 'fresh'} sim_age={d['sim_age_sec']}s "
                    f"wall_since_tf={d['wall_since_tf_sec']}s "
                    f"wall_since_clock={d['wall_since_clock_sec']}s "
                    f"odom_age={d['odom_sim_age_sec']}s wall_since_odom={d['wall_since_odom_sec']}s")
        p = self._poses.get(rid)
        age = None if p is None else round(time.monotonic() - p[3], 3)
        return f"amcl_pose={'missing' if p is None else 'stale'} wall_age={age}s"

    def moving(self, rid) -> bool:
        """odom 속도 근거 (TF 위치 소스만). amcl(Fake) 은 pose 변화로만 판정."""
        return rid in self._tf and self._tf[rid].moving()

    def stop_sample(self, rid):
        state = self._tf.get(rid)
        return (state.epoch, state.stamp, state.odom_stamp) if state and not state.stale_reason() else None

    def cancel_motion(self, rid):
        client = self._cancel.get(rid)
        if client is not None and client.service_is_ready():
            client.call_async(self._cancel_type.Request())   # 빈 요청 = 그 서버의 모든 goal


class Pending(str):
    """응답을 못 받은 RMF 요청 id. task_id 와 구분한다."""


class _RmfEvents:
    """관제 이벤트에 category='rmf' 를 붙이는 얇은 래퍼 (GUI/웹 로그 필터 · RMF 상황 로그)."""

    def __init__(self, node):
        self.node = node

    def _log(self, level, message, **kw):
        return getattr(self.node.events, level)(message, category='rmf', **kw)

    def info(self, message, **kw):
        return self._log('info', message, **kw)

    def warn(self, message, **kw):
        return self._log('warn', message, **kw)

    def error(self, message, **kw):
        return self._log('error', message, **kw)


class RmfBackend:
    name = 'rmf'
    requires_explicit_robots = True
    manages_summon = True
    external_traffic = True
    run_bid = staticmethod(run_bid)
    bid = None                         # L3-B: {'timeout': s, 'eligible': [...]} · 꺼짐(allocator:=own)이면 None
    cooperative = None                 # L3-C: {'stages': (leader, follower), 'route_zones': [...]} · 꺼짐이면 None

    def __init__(self, node, io=None):
        self.node = node
        self.ev = _RmfEvents(node)
        self._unconfirmed = {}             # robot_id → task_id (정지가 확인 안 된 이전 이동)
        self.fleet, self.waypoints, self.timeout = 'repair', {}, 300.0
        self.ledger, self.scope = None, ''
        self._keys, self._orphans, self._lock_file = {}, set(), None
        self._position_recovery = {}
        self._move_locks = {rid: Lock() for rid in node.robots}
        self._position_lock = Lock()
        self._orphan_lock = Lock()
        self._replays = {}                 # robot_id → 다시 실행된 booking
        source, use_ledger, zone_lanes, allocator, bid_timeout = 'amcl', True, False, 'own', 10.0
        cooperative = False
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
                        raise ValueError('RMF allowlist requires canonical Common waypoints')
                self.timeout = float(declare('rmf_timeout_sec', self.timeout).value)
                source = declare('rmf_pose_source', source).value
                use_ledger = bool(declare('rmf_request_ledger', True).value)
                zone_lanes = bool(declare('rmf_zone_lanes', False).value)
                allocator = declare('rmf_allocator', allocator).value
                bid_timeout = float(declare('rmf_bid_timeout_sec', bid_timeout).value)
                if allocator not in ('own', 'rmf_bid') or not bid_timeout > 0:
                    raise ValueError(f'rmf_allocator 는 own 또는 rmf_bid · 입찰 대기 > 0: {allocator} {bid_timeout}')
                cooperative = bool(declare('rmf_cooperative', False).value)
                mode = declare('rmf_transit_mode', 'standard').value
                if mode != 'standard':
                    raise ValueError(f'rmf_transit_mode 는 standard 만 지원: {mode}')
                if not use_ledger or not node.robots or not self.allowed_waypoints:
                    raise ValueError('표준 RMF 는 로봇 1대 이상 · 허용 목적지 · 요청 원장이 필요')
            if source not in ('amcl', 'tf'):
                raise ValueError(f'rmf_pose_source 는 amcl 또는 tf: {source}')
            self.io = io or RmfIo(node, source)
            db = getattr(node, 'db', None)
            if db is not None and use_ledger:
                if db.path == ':memory:':
                    raise RuntimeError('요청 원장을 남길 DB 파일이 없음 (메모리 DB)')
                if getattr(node, 'db_warning', ''):
                    raise RuntimeError('DB 를 새로 만들었다 → 이전 RMF 요청을 알 수 없음. 로봇 · RMF 를 확인하고 재시작')
                self._lock_file = open(f'{db.path}.rmf.lock', 'w')
                fcntl.flock(self._lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)   # 같은 원장의 관제는 하나
                self.ledger = RequestLedger(db)
                self.scope = f'{self.fleet}:{os.environ.get("ROS_DOMAIN_ID", "0")}'
                self._restore()
                self.io.on_replay = self._on_replay
                if (self._position_recovery or self._orphans) and hasattr(node, 'create_timer'):
                    node.create_timer(1.0, self.recover_startup)
            if declare and self.ledger is None:
                raise ValueError('concurrent RMF requires a persistent ledger')
            if zone_lanes:
                self._enable_zone_lanes()
            if allocator == 'rmf_bid':
                self.enable_bid(bid_timeout)
        except Exception as error:         # RMF 메시지 없음 등 → 이동은 전부 거절 (fail-closed)
            self.io = None
            node.events.error(f'move_backend:=rmf 사용 불가: {error}')
        if cooperative and self.io is not None:
            try:
                self.enable_cooperative(load_policy())
            except Exception as error:     # 설정 오류 → 협동 요청만 거절 (기존 _validate), 나머지 RMF 이동은 그대로
                node.events.error(f'L3-C 협동 운반 사용 불가: {error}')

    def _enable_zone_lanes(self):
        """L3-A: 구역 잠금을 RMF lane closure 로 알리고, 닫힘(ack)이 확인되면 다른 로봇의 RMF 이동을 막지 않는다."""
        res = self.node.reservations
        self.io.enable_zone_lanes()
        res.lanes_synced = self.io.lanes_synced
        res.on_zones_changed = self.io.publish_zones
        res.zone_lanes = True
        self.io.publish_zones(res.zone_snapshot())        # 기동 시 현재 상태 (adapter 가 ack 해야 이동 시작)
        self.ev.info('L3-A lane closure 켜짐: 장비 구역 잠금 → RMF lane 닫힘 확인 후 장비 명령')

    # ── L3-B: RMF Dispatcher 입찰 배정 (로봇 1대 작업 · 입찰은 한 번에 하나)
    def enable_bid(self, timeout):
        self.io.enable_dispatch()
        self.bid, self._bid_lock = {'timeout': timeout, 'eligible': None, 'requires': None, 'changed': 0.0}, Lock()
        self._eligible_lock = Lock()
        if hasattr(self.node, 'create_timer'):
            self.node.create_timer(0.5, self.publish_eligible)
        self.ev.info(f'L3-B RMF 입찰 배정 켜짐 · 배정 대기 {timeout:.0f}s')

    def eligible(self, requires=None):
        """입찰에 넣을 로봇: Allocator 와 같은 조건 (대기 중 · 배터리 기준 이상 · 품목의 requires)."""
        need = getattr(getattr(self.node, 'allocator', None), 'assign_min', 0.0)
        return sorted(r.id for r in self.node.robots.values()
                      if r.available() and r.battery >= need and Allocator.matches(r, requires))

    def publish_eligible(self):
        with self._eligible_lock:
            now = self.eligible(self.bid['requires'])
            if now != self.bid['eligible']:
                self.bid['eligible'], self.bid['changed'] = now, time.monotonic()
                self.io.publish_eligible(now)

    def dispatch(self, task, loc, check):
        """loc 까지 로봇을 정하지 않고 입찰. underway 로 배정되면 (로봇, booking), 아니면 취소 · 정지 확인 후 None.
        품목을 처리할 유휴 로봇이 없으면 입찰하지 않고 False."""
        with self._bid_lock:                            # 앞 입찰이 확정되거나 폴백될 때까지 기다린다
            requires = getattr(task, 'bid_requires', None) or self.node.locs['items'][task.items[0]].get('requires')
            if not self.eligible(requires):
                return False
            self.bid['requires'] = requires                 # 입찰이 끝날 때까지 이 조건의 로봇만 참가
            try:
                return self._dispatch(task, loc, check)
            finally:
                self.bid['requires'] = None

    def _dispatch(self, task, loc, check):
        io, res, hold = self.io, self.node.reservations, f'bid:{task.id}'
        key, booking, who, sent = None, None, None, False
        try:
            if io is None or not io.ready() or not self.can_go(loc) or self.ledger is None:
                raise RuntimeError('RMF 연결 · 허용 목적지 · 원장 확인 불가')
            while not (res.try_acquire(loc, hold) and res.start_transit(hold)):
                check()
                time.sleep(POLL)
            yaw = location_xyyaw(self.node.locs, loc)[2]
            payload = {'type': 'dispatch_task_request', 'request': {
                'category': 'compose', 'fleet_name': self.fleet, 'description': {
                    'category': 'go_to_place', 'phases': [{'activity': {'category': 'go_to_place', 'description': {
                        'one_of': [{'waypoint': self.waypoints.get(loc, loc), 'orientation': yaw}]}}}]}}}
            prefix = f'{task.id}:*:{loc}:'
            key = f'{prefix}{self.ledger.released_count(prefix)}'
            if not (self.ledger.register(key, payload, self.scope, '*', loc, task.id)
                    and self.ledger.claim(key, location_xyyaw(self.node.locs, loc)[:2])):
                key = None if self.ledger.get(key) is None else key
                raise RuntimeError('요청 원장 기록 실패 또는 다른 입찰 미종결')
            wire = self.ledger.get(key)['wire_request_id']
            self.publish_eligible()
            while time.monotonic() < self.bid['changed'] + ELIGIBLE_SETTLE_SEC:
                time.sleep(POLL)
            check()
            sent = True
            io.send({**payload, 'request': {**payload['request'], 'labels': [label_of(wire)]}}, wire)
            reply = self._wait(lambda: io.response(wire), RESPONSE_SEC)
            if reply is None:
                raise RuntimeError('Dispatcher 응답 없음')
            self.ledger.acknowledge(key, reply)
            booking = _accepted_booking(reply)
            if reply.get('success') is False or booking is None:
                sent = reply.get('success') is not False          # 확정 거절이면 보낸 작업이 없다
                raise RuntimeError(f'Dispatcher 거절: {reply.get("errors")}')
            end = time.monotonic() + self.bid['timeout']
            while True:
                check()
                who, status = io.assigned(booking), io.status(booking)
                if status in TERMINAL:
                    raise RuntimeError(f'입찰 작업 {booking} {status}')
                if who and status == 'underway':
                    break
                if time.monotonic() > end:
                    raise TimeoutError(f'{self.bid["timeout"]:.0f}s 안에 배정 확정 안 됨')
                time.sleep(POLL)
            robot = self.node.robots.get(who)
            with self.node.lock:
                if robot is None or not robot.available() or not Allocator.matches(robot, self.bid['requires']):
                    raise RuntimeError(f'{who} 는 관제 기준으로 배정 불가 (바쁨 · 장착 도구 · 가동 목록 밖)')
                if not self.ledger.assign(key, who):
                    raise RuntimeError(f'{who} 원장 배정 실패 (다른 미종결 요청)')
                robot.task_id, robot.state = task.id, RobotState.MOVING
                self._keys[who], self._unconfirmed[who] = key, booking
                res.rename_transit(hold, who)
                res.release_all(hold)
                res.try_acquire(loc, who)
            self.ev.info(f'RMF 입찰 {booking} → {who} 배정 ({loc})', robot_id=who, task_id=task.id)
            return robot, booking
        except Exception as error:
            self.ev.warn(f'RMF 입찰 실패 → own: {error}', task_id=task.id)
            self._abandon(key, booking, who, hold, sent)
            return None

    def _abandon(self, key, booking, who, hold, sent):
        """입찰 취소 → RMF 작업 종결 · 배정 로봇 MoveTo 정지 확인 → 원장 · 예약 해제. 확인 못 하면 보류 유지 (fail-closed)."""
        io, res = self.io, self.node.reservations
        if sent and booking is None:                    # 보냈는지 모르는데 booking 도 모름 → 취소할 수 없다
            if key:
                self.ledger.uncertain(key, 'no_api_response')
            res.hold_transit(hold)
            self.ev.error('입찰 요청 결과 미확인 · 예약 유지 · RMF 확인 후 재시작', robot_id=hold)
            return
        if booking and io.status(booking) not in TERMINAL:
            io.send({'type': 'cancel_task_request', 'task_id': booking})
        end = time.monotonic() + STOP_CONFIRM_SEC
        while booking and time.monotonic() < end:
            who = who or io.assigned(booking)
            if io.status(booking) in TERMINAL and not (who in self.node.robots and io.action_active(who)):
                break
            time.sleep(POLL)
        else:
            if booking:
                res.hold_transit(hold)
                self.ev.error(f'입찰 취소 {booking} 정지 미확인 · RMF 이동 보류', robot_id=who or hold)
                return
        row = self.ledger.get(key) if key else None
        if row is not None and row['released_at'] is None:
            self.ledger.release(key, row['final_status'] or ('canceled' if booking else 'not_sent'))
        res.release_all(hold)
        res.end_transit(hold)

    def adopt(self, robot, loc, booking, check) -> bool:
        """입찰로 이미 출발한 booking 을 그 로봇의 이동으로 넘겨받아 도착 · 정지를 확인한다 (_drive 뒷부분과 같은 판정)."""
        io, rid, done = self.io, robot.id, False
        robot.target = loc
        try:
            end = time.monotonic() + self.timeout
            while time.monotonic() < end and not self.node.estop:
                check()
                if not io.standard_traffic_ready():
                    break
                status = io.status(booking)
                if status in TERMINAL:
                    if status == 'completed' and self._arrived(robot, loc):
                        done = True
                        return self._release(rid, 'completed', booking, arrival=loc)
                    self.ev.error(f'RMF 입찰 작업 {booking} {status} · 도착 확인 안 됨', robot_id=rid)
                    break
                time.sleep(POLL)
            return False
        finally:
            robot.target = ''
            if not done:
                self._request_stop(rid, booking)
                if not self._confirm_stop(robot, booking):
                    self._unconfirmed[rid] = booking
                    self.node.reservations.hold_transit(rid)
                    self.ev.error('정지 미확인 · 예약과 장비 인터락 유지', robot_id=rid)

    # ── L3-C: 협동 운반 (RMF 집결 → 정지 확인 → 구역 잠금 · lane 닫힘 → 실행기 → 위치 재동기화)
    def enable_cooperative(self, policy):
        cfg = (policy or {}).get('cooperative') or {}
        stages = tuple((cfg.get('stages') or {}).get(k) for k in ('leader', 'follower'))
        zones = list(cfg.get('route_zones') or [])
        if not all(stages) or stages[0] == stages[1] or not all(map(self.can_go, stages)):
            raise ValueError(f'집결 지점이 RMF 허용 목적지가 아님: {stages}')
        unknown = [z for z in zones if z not in (self.node.locs.get('zones') or {})]
        if unknown:
            raise ValueError(f'운반 경로 구역이 locations.yaml zones 에 없음: {unknown}')
        tasks = {}
        for name, spec in (cfg.get('tasks') or {}).items():           # 작업별 stage · route_zones (BUMPER_SUPPLY · BUMPER_DISPOSE · ASSIST)
            pair = tuple((spec.get('stages') or {}).get(k) for k in ('leader', 'follower'))
            if not all(pair) or pair[0] == pair[1] or not all(map(self.can_go, pair)):
                raise ValueError(f'{name} 집결 지점이 RMF 허용 목적지가 아님: {pair}')
            by_wp = {wp: list(zs or []) for wp, zs in (spec.get('route_zones') or {}).items()}
            bad = [z for zs in by_wp.values() for z in zs if z not in (self.node.locs.get('zones') or {})]
            if bad:
                raise ValueError(f'{name} 경로 구역이 locations.yaml zones 에 없음: {bad}')
            tasks[name] = {'stages': pair, 'route_zones': by_wp}
        self.cooperative = {'stages': stages, 'route_zones': zones}
        if tasks:                                   # 작업별 설정이 있을 때만 (없으면 기존 협동 계약 그대로)
            self.cooperative.update(tasks=tasks, allow=list(cfg.get('allow') or ['BUMPER_SUPPLY']))
        self.ev.info(f'L3-C 협동 운반 켜짐: RMF 집결 {stages[0]} · {stages[1]} · 경로 구역 {zones or "없음"}')

    def stages_for(self, task_type=None):
        t = (self.cooperative.get('tasks') or {}).get(task_type or '')
        return tuple(t['stages']) if t else tuple(self.cooperative['stages'])

    def route_zones_for(self, task_type=None, workplace=''):
        t = (self.cooperative.get('tasks') or {}).get(task_type or '')
        return list(t['route_zones'].get(workplace, [])) if t else list(self.cooperative['route_zones'])

    def gather(self, pair, check, task_type=None):
        """두 로봇을 작업별 집결 지점(task_type · 없으면 기본 협동)으로 동시에 RMF 이동. 둘 다 도착 · 정지가 확인되면 (True, '')."""
        results = {}

        def run(robot, stage):
            try:
                results[robot.id] = (self.go(robot, stage, check), '')
            except Exception as error:     # check() 의 취소 · 비상정지 등
                results[robot.id] = (False, str(error) or type(error).__name__)

        threads = [threading.Thread(target=run, args=(r, stage), daemon=True)
                   for r, stage in zip(pair, self.stages_for(task_type))]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        failed = [f'{r.id}{" " + results[r.id][1] if results[r.id][1] else ""}'
                  for r in pair if not results.get(r.id, (False,))[0]]
        return not failed, ', '.join(failed)

    def wait_lanes_closed(self, timeout=None) -> bool:
        """협동 구역 잠금 스냅샷을 adapter 가 확인(ack)할 때까지. zone_lanes 꺼짐이면 바로 True."""
        res = self.node.reservations
        end = time.monotonic() + (COOP_LANE_ACK_SEC if timeout is None else timeout)
        while not res.lanes_synced():
            if self.node.estop or time.monotonic() > end:
                self.ev.error('lane closure ACK 시간 초과')
                return False
            time.sleep(POLL)
        self.ev.info('lane closure ACK 확인')
        return True

    def resync_external(self, robot) -> str:
        """RMF 밖(협동 실행기 Nav2)에서 움직인 로봇의 관제 위치를 정지 pose 로 다시 맞춘다 → 가장 가까운 장소 이름.
        정지 · 장소(ARRIVE_TOL_M 안)를 확인 못 하면 '' · 그 로봇 위치를 모름으로 두고 새 RMF 이동을 보류한다."""
        end = time.monotonic() + STOP_CONFIRM_SEC
        pose = None
        while pose is None and time.monotonic() < end:
            pose = self._still(robot.id)
            if pose is None:
                time.sleep(POLL)
        if pose is not None:
            robot.x, robot.y = pose[:2]
            dist, name = min((math.dist(pose[:2], location_xyyaw(self.node.locs, n)[:2]), n)
                             for n in self.node.locs['locations'])
            if dist <= ARRIVE_TOL_M:
                self.ev.info(f'위치 재동기화 {robot.id} → {name} ({dist:.2f} m)', robot_id=robot.id)
                return name
        self.node.reservations.hold_transit(f'{robot.id}:coop')
        self.ev.error('협동 후 위치를 장소와 맞추지 못함 → 새 RMF 이동 보류 · 로봇 확인 후 재시작',
                               robot_id=robot.id)
        return ''

    # ── 요청 원장
    def _restore(self):
        """지난 실행의 닫히지 않은 요청 → 로봇별 격리 (전송 전인 것만 바로 닫는다)."""
        res = self.node.reservations
        for row in self.ledger.unresolved(self.scope):
            key, rid = row['request_id'], row['robot_id']
            if row['phase'] == 'new' or row['final_status'] == 'rejected':   # 안 보냄 · 확정 거절: 작업이 없다
                self.ledger.release(key, 'not_sent' if row['phase'] == 'new' else 'rejected')
                continue
            res.hold_transit(rid)
            res.try_acquire(row['destination'], rid)
            if rid in self.node.robots:
                self.node.robots[rid].location = ''
            self._unconfirmed[rid] = row['booking_id'] or Pending(row['wire_request_id'])
            self._keys[rid] = key
            self._orphans.add(rid)
            self.ev.error(f'RMF 미종결 요청 {key} ({row["phase"]}) → {rid} 격리 · 취소 · 정지 확인 필요',
                                   robot_id=rid)
        for rid, row in self.ledger.last_bookings(self.scope).items():
            if (rid in self.node.robots and rid not in self._unconfirmed
                    and row['released_at'] is not None and row['final_status'] == 'completed'):
                self.node.robots[rid].location = ''
                self._position_recovery[rid] = row
                res.hold_transit(f'{rid}:position')
                res.try_acquire(row['destination'], rid)
        if self._orphans:
            threading.Thread(target=self._cancel_orphans, daemon=True).start()

    def recover_startup(self):
        self.recover_positions()
        with self._orphan_lock:
            for rid in list(self._orphans):
                robot = self.node.robots.get(rid)
                booking = self._unconfirmed.get(rid)
                if robot is None or not booking:
                    continue
                if self.io.ready():
                    self._confirm_stop(robot, booking, timeout=STILL_SEC + POLL)

    def recover_positions(self):
        """Released completion is a candidate; restore only with fresh, matching RMF and pose evidence."""
        with self._position_lock:
            for rid, row in list(self._position_recovery.items()):
                booking = row['booking_id']
                if self.io.status(booking) != 'completed':
                    continue
                pose = self._still(rid)
                if pose is None or self.io.status(booking) != 'completed' or rid in self._replays:
                    continue
                if self._reserve_arrival(self.node.robots[rid], row['destination'], pose):
                    self._publish_arrival(self.node.robots[rid], row['destination'])
                    self.node.reservations.end_transit(f'{rid}:position')
                    del self._position_recovery[rid]

    def _reserve_arrival(self, robot, destination, pose):
        x, y, _ = location_xyyaw(self.node.locs, destination)
        if not math.dist(pose[:2], (x, y)) <= ARRIVE_TOL_M:
            return False
        if not self.node.reservations.try_acquire(destination, robot.id):
            return False
        robot.x, robot.y = pose[:2]
        if len(pose) > 2:
            robot.yaw = pose[2]
        return True

    def _publish_arrival(self, robot, destination):
        robot.location = destination
        self.node.reservations.release_all(robot.id, keep=destination)

    def _on_replay(self, booking):
        row = self.ledger.by_booking(self.scope, booking)
        if row is None or row['released_at'] is None:
            return
        rid = row['robot_id']
        self._replays[rid] = booking
        self.node.reservations.hold_transit(f'{rid}:replay')
        self.ev.error(f'RMF 작업 재실행 감지 {booking} (원장 밖의 같은 id 전송) → 취소 · 격리', robot_id=rid)
        self.io.send({'type': 'cancel_task_request', 'task_id': booking})
        self.io.cancel_motion(rid)

    def _confirm_replay(self, robot) -> bool:
        booking = self._replays[robot.id]
        end = time.monotonic() + STOP_CONFIRM_SEC
        while time.monotonic() < end:
            if self.io.status(booking) in TERMINAL:
                pose = self._still(robot.id)
                if pose is not None:
                    robot.x, robot.y = pose[:2]
                    self.node.reservations.end_transit(f'{robot.id}:replay')
                    self._replays.pop(robot.id, None)
                    return True
            time.sleep(POLL)
        return False

    def close(self):
        if self._lock_file:
            self._lock_file.close()

    def _cancel_orphans(self):
        end = time.monotonic() + ORPHAN_WAIT_SEC
        while not self.io.ready() and time.monotonic() < end:
            time.sleep(POLL)
        for rid in list(self._orphans):
            self._cancel_orphan(rid)

    def _cancel_orphan(self, rid):
        """취소만 보낸다 (해제 판단은 _confirm_stop). 직접 태스크의 booking id 는 요청 id 와 같다."""
        task_id = self._unconfirmed.get(rid)
        if task_id:
            booking = task_id if not isinstance(task_id, Pending) else None
            self._request_stop(rid, booking)

    def _request_stop(self, rid, booking):
        if booking and self.io.status(booking) not in TERMINAL:
            try:
                self.io.send({'type': 'cancel_task_request', 'task_id': booking})
            except Exception as error:
                self.ev.error(f'RMF 취소 요청 실패: {error}', robot_id=rid)
        if self.io.action_active(rid) or not booking or self.io.status(booking) != 'completed':
            try:
                self.io.cancel_motion(rid)
            except Exception as error:
                self.ev.error(f'MoveTo 취소 요청 실패: {error}', robot_id=rid)

    def _claim(self, robot, loc, payload):
        """(보낼 payload, 요청 id). 원장이 없으면 (payload, None)."""
        if self.ledger is None:
            return payload, None
        prefix = f'{robot.task_id or "summon"}:{robot.id}:{loc}:'
        key = f'{prefix}{self.ledger.released_count(prefix)}'      # 닫히기 전의 재호출은 같은 키
        if not self.ledger.register(key, payload, self.scope, robot.id, loc, robot.task_id or ''):
            raise RuntimeError(f'요청 {key} 의 내용이 처음 기록과 다름')
        if not self.ledger.claim(key, location_xyyaw(self.node.locs, loc)[:2]):
            raise RuntimeError(f'요청 {key} 전송 권한 없음 (이미 보냈거나 {robot.id} 의 다른 요청이 미종결)')
        self._keys[robot.id] = key
        wire = self.ledger.get(key)['wire_request_id']
        request = {**payload['request'], 'labels': [label_of(wire)]}
        return {**payload, 'request': request}, wire

    def _record(self, rid, method, *args):
        """전송 뒤의 원장 갱신. 실패해도 주행 제어는 계속하고, 행은 미종결로 남는다(재시작 때 격리)."""
        key = self._keys.get(rid)
        if self.ledger is None or key is None:
            return
        try:
            getattr(self.ledger, method)(key, *args)
        except Exception as error:
            self.ev.error(f'RMF 요청 원장 갱신 실패: {error}', robot_id=rid)

    def can_go(self, loc):
        return self.allowed_waypoints is None or loc in self.allowed_waypoints

    def go(self, robot, loc, check=lambda: None) -> bool:
        move_lock = self._move_locks[robot.id]
        if not move_lock.acquire(blocking=False):
            return self._refuse(robot, '이미 처리 중인 이동 요청')
        try:
            return self._go(robot, loc, check)
        finally:
            move_lock.release()

    def _go(self, robot, loc, check) -> bool:
        if not self.can_go(loc):
            return self._refuse(robot, f'{loc}: RMF graph에서 승인되지 않은 목적지')
        if self.io is None:
            self.ev.error(f'RMF 사용 불가 → {loc} 이동 거절', robot_id=robot.id)
            return False
        if robot.id in self._position_recovery:
            self.recover_positions()
            if robot.id in self._position_recovery:
                return self._refuse(robot, '이전 완료 위치와 RMF 상태 대조 필요')
        # Reconcile the old move before acquiring a new destination.
        if robot.id in self._unconfirmed:
            check()
            with self._orphan_lock:
                if robot.id in self._unconfirmed and not self._confirm_stop(robot, self._unconfirmed[robot.id]):
                    return self._refuse(robot, '이전 이동의 정지가 확인되지 않음')
        return reservation_go(self.node, robot, loc, check, drive=lambda dest: self._drive(robot, dest, check))

    def _refuse(self, robot, why) -> bool:
        self.ev.error(f'RMF 이동 거절: {why}', robot_id=robot.id, task_id=robot.task_id)
        return False

    def _drive(self, robot, loc, check) -> bool:
        if not self.can_go(loc):
            return self._refuse(robot, f'{loc}: RMF graph에서 승인되지 않은 목적지')
        io, res, rid = self.io, self.node.reservations, robot.id
        check()
        if self.node.estop:
            return False
        if not getattr(robot, 'arm_safe', True):
            return self._refuse(robot, '팔 상태 확인 필요')
        if getattr(robot, 'control_override', '') in ('MANIPULATION', 'QUARANTINED'):
            return self._refuse(robot, f'제어권 {robot.control_override} · 베이스 이동 금지')
        for other in list(self._replays):     # 어느 로봇의 재실행이든 정지 확인 전에는 보류
            if not self._confirm_replay(self.node.robots[other]):
                return self._refuse(robot, f'{other} 의 재실행 작업 정지가 확인되지 않음')
        if not io.ready():
            return self._refuse(robot, 'RMF task API 또는 상태 중계 없음')
        pose = io.pose(rid)
        if pose is None:
            diagnostic = getattr(io, 'pose_diagnostic', lambda _rid: 'stale or missing')
            detail = diagnostic(rid)
            return self._refuse(robot, f'최신 위치 없음 · {detail}')
        if io.action_active(rid):
            return self._refuse(robot, 'move_to 가 이미 실행 중')
        if not io.standard_traffic_ready():
            return self._refuse(robot, 'RMF Schedule 또는 MoveTo 취소 서비스 확인 불가')
        waypoint = self.waypoints.get(loc, loc)
        yaw = location_xyyaw(self.node.locs, loc)[2]
        told = False
        while not res.start_transit(rid):  # 로봇 동선 구역이 잠겨 있으면 RMF 경로를 확인할 수 없으므로 제자리 대기
            check()
            with self.node.lock:
                if self.node.estop:
                    return False
                robot.state = RobotState.WAITING
            if not told:
                self.ev.info(f'잠긴 구역 또는 다른 로봇의 RMF 이동 → {loc} RMF 요청 보류', robot_id=rid, task_id=robot.task_id)
                told = True
            time.sleep(POLL)
        task_id, done, request, final = None, False, None, 'completed'
        try:
            payload = {
                'type': 'robot_task_request', 'fleet': self.fleet, 'robot': rid,
                'request': {'category': 'compose', 'description': {
                    'category': 'go_to_place', 'phases': [{'activity': {
                        'category': 'go_to_place', 'description': {'one_of': [{'waypoint': waypoint, 'orientation': yaw}]}}}]}}}
            try:
                payload, wire = self._claim(robot, loc, payload)
            except Exception as error:     # 기록 못 하면 보내지 않는다
                done, final = True, 'not_sent'
                return self._refuse(robot, f'요청 원장 기록 실패: {error}')
            # The publish call can raise after DDS has accepted the sample.
            request = wire
            with self.node.lock:
                try:
                    check()
                except Exception:
                    done, final = True, 'not_sent'
                    raise
                if self.node.estop or not io.standard_traffic_ready():
                    done, final = True, 'not_sent'
                    return False
                robot.state = RobotState.MOVING
                robot.target = loc
                if request is not None:
                    self._unconfirmed[rid] = Pending(request)
                try:
                    request = io.send(payload, request) if request is not None else io.send(payload)
                    self._unconfirmed[rid] = Pending(request)
                except Exception as error:
                    self._record(rid, 'uncertain', 'publish_result_unknown')
                    io.cancel_motion(rid)
                    return self._refuse(robot, f'RMF publish 결과 미확인 · 예약 유지: {error}')
            reply = self._wait(lambda: io.response(request), RESPONSE_SEC)
            if reply is None:
                self._record(rid, 'uncertain', 'no_api_response')
                io.cancel_motion(rid)
                return self._refuse(robot, 'RMF 응답 없음 · 예약 유지')
            self._record(rid, 'acknowledge', reply)
            if reply.get('success') is False:
                if not self._rejection_recorded(rid):
                    io.cancel_motion(rid)
                    return self._refuse(robot, 'RMF 거절 확정 불가 · 예약 유지')
                done, final = True, 'rejected'
                return self._refuse(robot, f'RMF 가 작업을 거절: {reply.get("errors")}')
            booking = _accepted_booking(reply)
            if booking is None or not self._booking_recorded(rid, booking):
                io.cancel_motion(rid)
                return self._refuse(robot, 'RMF booking 미확인 · 예약 유지')
            task_id = self._unconfirmed[rid] = booking
            self.ev.info(f'RMF 작업 {task_id} → {loc}', robot_id=rid, task_id=robot.task_id)
            end = time.monotonic() + self.timeout
            while time.monotonic() < end and not self.node.estop:
                check()                    # 작업 취소면 예외 → finally 에서 정지
                if not io.standard_traffic_ready():
                    break
                status = io.status(task_id)
                if status in TERMINAL:
                    if status == 'completed' and self._arrived(robot, loc):
                        done = True
                        if not self._release(rid, 'completed', task_id, arrival=loc):
                            self._unconfirmed[rid] = Pending(request) if request else task_id
                            return False
                        return True
                    self.ev.error(f'RMF 작업 {task_id} {status} · 도착 확인 안 됨', robot_id=rid)
                    break
                time.sleep(POLL)
            return False
        finally:
            robot.target = ''
            if done and final != 'completed':
                self._release(rid, final)
            elif not done and task_id is not None:
                self._request_stop(rid, task_id)
                if not self._confirm_stop(robot, task_id):
                    self._unconfirmed[rid] = task_id
                    detail = getattr(self.io, 'pose_diagnostic', lambda _rid: '')(rid)
                    suffix = f' · 위치 근거 {detail}' if detail else ''
                    self.ev.error(f'정지 미확인 · 예약과 장비 인터락 유지{suffix}', robot_id=rid)
            elif not done and rid not in self._unconfirmed:
                self._unconfirmed[rid] = Pending(request) if request else None
            if rid in self._unconfirmed:
                res.hold_transit(rid)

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
        if not getattr(self.io, 'motion_known', lambda _rid: True)(rid):
            return None
        evidence = getattr(self.io, 'stop_sample', None)
        first = evidence(rid) if evidence else None
        if rid in getattr(self.io, '_tf', {}) and first is None:
            return None
        if self.io.action_active(rid) or moving(rid):
            return None
        start = self.io.pose(rid)
        end = time.monotonic() + STILL_SEC
        while start is not None and time.monotonic() < end:
            time.sleep(POLL)
            now = self.io.pose(rid)
            if (now is None or self.io.action_active(rid) or moving(rid)
                    or math.dist(start[:2], now[:2]) > STILL_TOL_M
                    or (len(start) > 2 and abs(math.remainder(now[2] - start[2], 2 * math.pi)) > STILL_TOL_RAD)):
                return None
        last = evidence(rid) if evidence else None
        if first is not None and (last is None or first[0] != last[0]
                                  or last[1] <= first[1] or last[2] <= first[2]):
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

    def _booking_recorded(self, rid, booking):
        key = self._keys.get(rid)
        if key is None:
            return True
        try:
            row = self.ledger.get(key)
            return row is not None and row['booking_id'] == booking
        except Exception as error:
            self.ev.error(f'RMF booking 조회 실패: {error}', robot_id=rid)
            return False

    def _rejection_recorded(self, rid):
        key = self._keys.get(rid)
        if key is None:
            return True
        try:
            row = self.ledger.get(key)
            return row is not None and row['final_status'] == 'rejected'
        except Exception:
            return False

    def _release(self, rid, outcome='stopped', booking=None, *, arrival=None):
        key = self._keys.get(rid)
        if key is not None:
            try:
                if booking is not None:
                    row = self.ledger.get(key)
                    if not row or row['booking_id'] != booking:
                        return False
                if not self.ledger.release(key, outcome):
                    return False
            except Exception as error:
                self.ev.error(f'RMF 요청 원장 해제 실패: {error}', robot_id=rid)
                return False
        if arrival is not None:
            self._publish_arrival(self.node.robots[rid], arrival)
        self.node.reservations.end_transit(rid)
        self._unconfirmed.pop(rid, None)
        self._keys.pop(rid, None)
        self._orphans.discard(rid)
        if outcome in ('completed', 'stopped'):
            self.ev.info('RMF 정지 확인 · 이동 예약 해제', robot_id=rid)
        return True

    def _confirm_stop(self, robot, task_id, timeout=None) -> bool:
        """RMF 작업 종결 + move_to 종결 + pose 정지. task_id 를 모르면 (응답 유실) 확인 불가."""
        if task_id is None:
            return False
        if isinstance(task_id, Pending):
            reply = self.io.response(task_id)
            labeled = getattr(self.io, 'labeled', None)
            if reply is None and labeled and labeled(str(task_id), label_of(task_id)):
                reply = {'success': True, 'state': {'booking': {'id': str(task_id)}}}    # relay 가 본 booking
            if reply is None:
                return False
            if reply.get('success') is False:
                self._record(robot.id, 'acknowledge', reply)
                if not self._rejection_recorded(robot.id) or self._still(robot.id) is None:
                    return False
                return self._release(robot.id, 'rejected')
            task_id = _accepted_booking(reply)
            if task_id is None:
                return False
            self._record(robot.id, 'acknowledge', reply)
            if not self._booking_recorded(robot.id, task_id):
                return False
            self._unconfirmed[robot.id] = task_id
            if robot.id not in self._orphans:
                self._cancel_orphan(robot.id)
        if robot.id in self._orphans:
            self._cancel_orphan(robot.id)
        end = time.monotonic() + (STOP_CONFIRM_SEC if timeout is None else timeout)
        while time.monotonic() < end:
            status = self.io.status(task_id)
            if status in TERMINAL:
                pose = self._still(robot.id)
                if pose is not None and self.io.status(task_id) == status:
                    robot.x, robot.y = pose[:2]
                    key = self._keys.get(robot.id)
                    if status == 'completed' and key is not None:
                        row = self.ledger.get(key)
                        if not row or row['booking_id'] != task_id:
                            return False
                        if not self._reserve_arrival(robot, row['destination'], pose):
                            return False
                        return self._release(robot.id, 'completed', task_id, arrival=row['destination'])
                    return self._release(robot.id, booking=task_id)
            time.sleep(POLL)
        return False
