"""협동 운반 브리지 서버 (PC A) → /cooperative_transport · PR #37 관제 ↔ Nav2 MoveTo + PR #36 Isaac 연동.

동작 구조:
  1. Nav2 집결 (PHASE_GATHERING):
     /<leader>/move_to, /<follower>/move_to (Nav2+AMCL) 액션 클라이언트로 두 로봇을 동시에
     locations.yaml의 범퍼 픽업 거치대 전면 집결 지점까지 자율주행시킨다.
  2. 폐쇄 사슬 파지·운반·안착 (PHASE_TRANSPORTING ~ PHASE_RETREATING):
     Isaac Sim 240Hz CoopTaskRunner 에 "<cid> start_nav2 ..." 를 전달하여
     측면 정밀 도킹 → 42mm 날개 파지(0.620 rad 예압) → +18cm 부양 → 폐쇄사슬 운반 → 수령 거치대 안착 → 중앙 복도 이탈을 수행한다.
  3. Nav2 충전소 복귀 (PHASE_RETURNING):
     Isaac 으로부터 "<cid> nav2_return ..." 수신 즉시 /<leader>/move_to, /<follower>/move_to 로
     각 로봇의 충전소(leader_home, follower_home)까지 Nav2 자율주행 복귀를 완료한다.
  (단위 테스트 등 MoveTo 서버가 없는 격리 환경에서는 자동으로 "<cid> start ..." 단독 모드로 폴백한다.)
"""
import itertools
import math
import os
import threading
import time
from typing import Dict, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import CooperativeTransport, MoveTo
from std_msgs.msg import String
from std_srvs.srv import Trigger

from repair_common import names
from repair_common.config_loader import bumper_route_zones, load_cooperative_policy, load_locations, load_timing, location_xyyaw

Feedback = CooperativeTransport.Feedback

def _b(token: str) -> bool:
    return token.strip().lower() in ('1', 'true', 'yes', 'ok')


class CooperativeBridgeServer(Node):
    def __init__(self):
        super().__init__('cooperative_bridge_server')
        coop_timing = load_timing()['coop']
        self.declare_parameter('timeout', float(coop_timing['bridge_s']))
        self.declare_parameter('stop_timeout', float(coop_timing['stop_s']))
        self._nav_timeout = float(coop_timing['nav_s'])
        default_use_nav2 = bool((load_cooperative_policy().get('cooperative') or {}).get('use_nav2', False))
        self.declare_parameter('use_nav2', default_use_nav2)
        # 1차 시연 기본값(use_nav2=false): Nav2 를 거치지 않고 Isaac 직접 메카넘 구동(start 모드)으로 전 구간 수행
        self.declare_parameter('allow_standalone_fallback', True)
        self.declare_parameter('move_server_wait_s', 3.0)
        self._cb = ReentrantCallbackGroup()
        self._session = f'{(int(time.time()) ^ os.getpid()) & 0xffff:04x}'
        self._ids = itertools.count(1)
        self._lock = threading.Lock()
        self._busy = False
        self._waiting = {}  # cid -> [Event, result_dict_or_None, goal_handle]
        self._move_clients: Dict[str, ActionClient] = {}
        self._pose_monitors: Dict[str, dict] = {}

        self._pub = self.create_publisher(String, names.COOP_CMD, 10)
        self.create_subscription(String, names.COOP_RESULT, self._on_result, 20, callback_group=self._cb)
        self._server = ActionServer(
            self,
            CooperativeTransport,
            names.COOPERATIVE_TRANSPORT,
            execute_callback=self._execute,
            goal_callback=self._admit,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb,
        )
        self.get_logger().info(
            f'협동 운반 bridge 대기 · {names.COOPERATIVE_TRANSPORT} (Nav2 MoveTo + {names.COOP_CMD} ↔ {names.COOP_RESULT})'
        )

    def _get_move_client(self, robot_id: str) -> ActionClient:
        with self._lock:
            cli = self._move_clients.get(robot_id)
            if cli is None:
                cli = ActionClient(self, MoveTo, names.ns(robot_id, names.MOVE_TO), callback_group=self._cb)
                self._move_clients[robot_id] = cli
            if robot_id not in self._pose_monitors:
                slot = {'gt': None, 'amcl': None}
                slot['gt_sub'] = self.create_subscription(
                    PoseStamped, f'/{robot_id}/sim_gt_pose',
                    lambda m, s=slot: s.__setitem__('gt', m), 10, callback_group=self._cb)
                slot['amcl_sub'] = self.create_subscription(
                    PoseWithCovarianceStamped, f'/{robot_id}/amcl_pose',
                    lambda m, s=slot: s.__setitem__('amcl', m), 10, callback_group=self._cb)
                slot['init_pub'] = self.create_publisher(PoseWithCovarianceStamped, f'/{robot_id}/initialpose', 10)
                slot['ready_cli'] = self.create_client(
                    Trigger, f'/{robot_id}/move_to_server/drive_ready', callback_group=self._cb)
                self._pose_monitors[robot_id] = slot
            return cli

    def _sync_nav2_return_handoff(self, robot_ids: Tuple[str, str]) -> None:
        """폐쇄사슬 운반 직후 AMCL 드리프트 정합 및 DriveGate 헬스 확인 (V2_CLEAN_RECOVERY_SPEC 3.6.4)."""
        reseeded = False
        for rid in robot_ids:
            slot = self._pose_monitors.get(rid)
            if not slot:
                continue
            gt = slot.get('gt')
            amcl = slot.get('amcl')
            if gt is not None:
                gp = gt.pose
                gyaw = 2.0 * math.atan2(gp.orientation.z, gp.orientation.w)
                need_seed = amcl is None
                if amcl is not None:
                    ap = amcl.pose.pose
                    ayaw = 2.0 * math.atan2(ap.orientation.z, ap.orientation.w)
                    dist = math.hypot(gp.position.x - ap.position.x, gp.position.y - ap.position.y)
                    dyaw = abs(math.remainder(gyaw - ayaw, math.tau))
                    need_seed = dist > 0.08 or dyaw > 0.08
                if need_seed:
                    init = PoseWithCovarianceStamped()
                    init.header.frame_id = 'map'
                    init.header.stamp = self.get_clock().now().to_msg()
                    init.pose.pose = gp
                    init.pose.covariance[0] = 0.015
                    init.pose.covariance[7] = 0.015
                    init.pose.covariance[35] = 0.010
                    slot['init_pub'].publish(init)
                    reseeded = True
                    self.get_logger().info(
                        f'{rid} 협동 복귀 전 AMCL 위치 재동기화 ({gp.position.x:.2f}, {gp.position.y:.2f}, yaw={gyaw:.2f})'
                    )
        if reseeded:
            time.sleep(0.45)
        for rid in robot_ids:
            slot = self._pose_monitors.get(rid)
            ready_cli = slot.get('ready_cli') if slot else None
            if ready_cli is None or not ready_cli.service_is_ready():
                continue
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                fut = ready_cli.call_async(Trigger.Request())
                t_end = time.monotonic() + 1.0
                while not fut.done() and time.monotonic() < t_end:
                    time.sleep(0.03)
                if fut.done() and getattr(fut.result(), 'success', False):
                    break
                time.sleep(0.10)

    def _admit(self, goal):
        with self._lock:
            valid = (
                not self._busy
                and all((
                    goal.task_id,
                    goal.leader_id,
                    goal.follower_id,
                    goal.pickup_location,
                    goal.receiving_location,
                    goal.leader_home,
                    goal.follower_home,
                ))
                and goal.leader_id != goal.follower_id
            )
            if not valid:
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def _execute(self, handle):
        try:
            return self._run_goal(handle)
        finally:
            with self._lock:
                self._busy = False

    @staticmethod
    def _is_encounter_msg(msg: str) -> bool:
        m = msg or ''
        return (
            'No safe encounter maneuver' in m
            or 'Encounter ' in m
            or (m.startswith('Nav2 returned status') and 'during yield' in m)
        )

    def _drive_pair_nav2(
        self,
        gh,
        leader_id: str,
        follower_id: str,
        goal_L: Tuple[float, float, float],
        goal_F: Tuple[float, float, float],
        nav_timeout: float = 240.0,
        loc_L: str = '',
        loc_F: str = '',
        stagger_follower_s: float = 0.0,
    ) -> Tuple[bool, str, bool, bool]:
        """두 로봇에 병렬로 Nav2 MoveTo 액션을 보내고 완료/취소/실패를 동기 감시한다.

        반환: (성공, 메시지, leader_stopped, follower_stopped).
        교행 코디네이터(EncounterMove) 양보로 일시 중단된 로봇은 상대 주행을 취소하지 않고 백오프 후 재시도한다.
        """
        cli_L = self._get_move_client(leader_id)
        cli_F = self._get_move_client(follower_id)
        mL = MoveTo.Goal(location=str(loc_L), x=float(goal_L[0]), y=float(goal_L[1]), yaw=float(goal_L[2]))
        mF = MoveTo.Goal(location=str(loc_F), x=float(goal_F[0]), y=float(goal_F[1]), yaw=float(goal_F[2]))
        accept_wait_s = max(8.0, float(load_timing().get('move_to', {}).get('accept_s', 8.0)))

        slots = {
            'L': {'rid': leader_id, 'cli': cli_L, 'goal': mL, 'sub': None, 'sub_t': 0.0,
                  'h': None, 'res': None, 'done_ok': False, 'done_msg': '', 'stopped': False,
                  'retries': 0, 'next_send': time.monotonic()},
            'F': {'rid': follower_id, 'cli': cli_F, 'goal': mF, 'sub': None, 'sub_t': 0.0,
                  'h': None, 'res': None, 'done_ok': False, 'done_msg': '', 'stopped': False,
                  'retries': 0, 'next_send': time.monotonic() + max(0.0, float(stagger_follower_s))},
        }
        deadline = time.monotonic() + nav_timeout
        cancel_sent = False
        abort_reason = ''

        while True:
            now = time.monotonic()
            if all(s['stopped'] and (s['done_ok'] or cancel_sent) for s in slots.values()):
                break
            if all(s['done_ok'] for s in slots.values()):
                break

            if gh.is_cancel_requested and not cancel_sent:
                gh.publish_feedback(Feedback(phase=Feedback.STOPPING, leader_stopped=False, follower_stopped=False))
                cancel_sent = True
                abort_reason = 'canceled'
                deadline = min(deadline, now + 12.0)
                for s in slots.values():
                    if s['h'] is not None and s['res'] is not None and not s['res'].done():
                        s['h'].cancel_goal_async()
                    elif s['sub'] is None and not s['done_ok']:
                        s['stopped'] = True

            for key, s in slots.items():
                if s['done_ok'] or (cancel_sent and s['stopped']):
                    continue
                if s['sub'] is None and not cancel_sent and now >= s['next_send']:
                    s['sub'] = s['cli'].send_goal_async(s['goal'])
                    s['sub_t'] = now
                    s['stopped'] = False
                if s['sub'] is not None and s['h'] is None:
                    if s['sub'].done():
                        h = s['sub'].result()
                        if h is None or not h.accepted:
                            s['sub'] = None
                            s['stopped'] = True
                            s['done_msg'] = f"{s['rid']} goal rejected"
                            if not cancel_sent:
                                cancel_sent = True
                                abort_reason = f"Nav2 MoveTo goal 거절 ({s['rid']})"
                                deadline = min(deadline, now + 10.0)
                                peer = slots['F' if key == 'L' else 'L']
                                if peer['h'] is not None and peer['res'] is not None and not peer['res'].done():
                                    peer['h'].cancel_goal_async()
                                elif peer['sub'] is None and not peer['done_ok']:
                                    peer['stopped'] = True
                        else:
                            s['h'] = h
                            s['res'] = h.get_result_async()
                    elif now - s['sub_t'] >= accept_wait_s:
                        # 수락 응답 시간 초과: 움직였을 수 있으므로 정지 미확인 처리 후 상대 취소
                        s['stopped'] = False
                        if not cancel_sent:
                            cancel_sent = True
                            abort_reason = f"Nav2 MoveTo goal 수락 시간 초과 ({s['rid']})"
                            deadline = min(deadline, now + 10.0)
                            peer = slots['F' if key == 'L' else 'L']
                            if peer['h'] is not None and peer['res'] is not None and not peer['res'].done():
                                peer['h'].cancel_goal_async()
                            elif peer['sub'] is None and not peer['done_ok']:
                                peer['stopped'] = True
                if s['res'] is not None and s['res'].done():
                    r = s['res'].result()
                    ok = (r.status == GoalStatus.STATUS_SUCCEEDED and bool(r.result.success))
                    msg = getattr(r.result, 'message', '') or ''
                    s['h'] = None
                    s['res'] = None
                    s['sub'] = None
                    s['stopped'] = True
                    if ok:
                        s['done_ok'] = True
                        s['done_msg'] = 'ok'
                    elif not cancel_sent and self._is_encounter_msg(msg) and s['retries'] < 6:
                        s['retries'] += 1
                        peer_busy = not slots['L' if key == 'F' else 'F']['done_ok']
                        backoff = 2.0 + 1.0 * s['retries'] + (5.5 if (key == 'F' and peer_busy) else 0.0)
                        s['next_send'] = now + backoff
                        self.get_logger().info(
                            f"{s['rid']} 협동 Nav2 교행 양보 재시도 ({s['retries']}/6, {backoff:.1f}s 대기): {msg}"
                        )
                    else:
                        s['done_msg'] = msg or f'status={r.status}'
                        if not cancel_sent:
                            cancel_sent = True
                            abort_reason = (
                                f"Nav2 MoveTo 실패 ({s['rid']}: {s['done_msg']})"
                            )
                            deadline = min(deadline, now + 10.0)
                            peer = slots['F' if key == 'L' else 'L']
                            if peer['h'] is not None and peer['res'] is not None and not peer['res'].done():
                                peer['h'].cancel_goal_async()
                            elif peer['sub'] is None and not peer['done_ok']:
                                peer['stopped'] = True

            if now >= deadline:
                if not cancel_sent:
                    cancel_sent = True
                    abort_reason = 'Nav2 MoveTo 시간 초과 · 정지 결과 미수신'
                    for s in slots.values():
                        if s['h'] is not None and s['res'] is not None and not s['res'].done():
                            s['h'].cancel_goal_async()
                        elif s['sub'] is None and not s['done_ok']:
                            s['stopped'] = True
                    deadline = now + 5.0
                    continue
                return False, abort_reason or 'Nav2 MoveTo 시간 초과 · 정지 결과 미수신', slots['L']['stopped'], slots['F']['stopped']

            time.sleep(0.05)

        if gh.is_cancel_requested or abort_reason == 'canceled':
            return False, 'canceled', slots['L']['stopped'], slots['F']['stopped']
        if slots['L']['done_ok'] and slots['F']['done_ok']:
            return True, 'ok', True, True
        msg = abort_reason or f"Nav2 MoveTo 실패 ({leader_id}={slots['L']['done_ok']}, {follower_id}={slots['F']['done_ok']})"
        return False, msg, slots['L']['stopped'], slots['F']['stopped']

    @staticmethod
    def _wait_terminal(handle, timeout_s: float) -> bool:
        fut = handle.get_result_async()
        end = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.done()

    def _wait_isaac_phase(self, cid: str, gh, ev: threading.Event, timeout: float, stop_timeout: float):
        deadline = time.monotonic() + timeout
        stop_sent = False
        while not ev.wait(0.05):
            now = time.monotonic()
            if gh.is_cancel_requested and not stop_sent:
                gh.publish_feedback(Feedback(phase=Feedback.STOPPING, leader_stopped=False, follower_stopped=False))
                self._pub.publish(String(data=f'{cid} stop'))
                self.get_logger().warn(f'{cid} 취소/비상정지 → Isaac stop 전송')
                stop_sent = True
                deadline = now + stop_timeout
            if now >= deadline:
                if not stop_sent:
                    self._pub.publish(String(data=f'{cid} stop'))
                    stop_sent = True
                    deadline = now + min(5.0, stop_timeout)
                    continue
                break
        with self._lock:
            _, res_info, _ = self._waiting.pop(cid, [None, None, None])
        return res_info, stop_sent

    def _run_goal(self, gh):
        g = gh.request
        if gh.is_cancel_requested:
            gh.canceled()
            return CooperativeTransport.Result(
                success=False,
                message='실행 전 취소 확인',
                leader_stopped=True,
                follower_stopped=True,
                returned_home=True,
                stock_at_pickup=True,
            )

        locations = load_locations()
        try:
            bumper_route_zones(load_cooperative_policy(), locations, g.pickup_location, g.receiving_location)
        except ValueError as exc:
            gh.abort()
            return CooperativeTransport.Result(
                success=False, message=str(exc), leader_stopped=True, follower_stopped=True,
                returned_home=True, stock_at_pickup=True,
            )

        timeout = float(self.get_parameter('timeout').value)
        stop_timeout = float(self.get_parameter('stop_timeout').value)
        want_nav2 = bool(self.get_parameter('use_nav2').value)
        nav2_ready = False
        if want_nav2:
            cli_L = self._get_move_client(g.leader_id)
            cli_F = self._get_move_client(g.follower_id)
            wait_s = float(self.get_parameter('move_server_wait_s').value)
            nav2_ready = cli_L.wait_for_server(timeout_sec=wait_s) and cli_F.wait_for_server(timeout_sec=wait_s)
            if not nav2_ready and not bool(self.get_parameter('allow_standalone_fallback').value):
                gh.abort()
                return CooperativeTransport.Result(
                    success=False,
                    message=f'MoveTo 서버 없음 ({g.leader_id}, {g.follower_id}) · 단독 모드 폴백 금지',
                    leader_stopped=True, follower_stopped=True, returned_home=False, stock_at_pickup=True,
                )

        if gh.is_cancel_requested:
            gh.canceled()
            return CooperativeTransport.Result(
                success=False,
                message='실행 전 취소 확인',
                leader_stopped=True,
                follower_stopped=True,
                returned_home=True,
                stock_at_pickup=True,
            )

        if nav2_ready:
            # 1단계: Nav2 병렬 집결 주행
            gh.publish_feedback(Feedback(phase=Feedback.GATHERING, leader_stopped=False, follower_stopped=False))
            leader_stage = location_xyyaw(locations, 'coop_stage_leader')
            follower_stage = location_xyyaw(locations, 'coop_stage_follower')
            self.get_logger().info(
                f'Nav2 협동 집결 시작: {g.leader_id}->{leader_stage[:2]}, {g.follower_id}->{follower_stage[:2]}'
            )
            ok_gather, msg_gather, st_L, st_F = self._drive_pair_nav2(
                gh, g.leader_id, g.follower_id, leader_stage, follower_stage,
                nav_timeout=self._nav_timeout, loc_L='coop_stage_leader', loc_F='coop_stage_follower',
            )
            if not ok_gather:
                if gh.is_cancel_requested or msg_gather == 'canceled':
                    gh.canceled()
                    return CooperativeTransport.Result(
                        success=False, message='Nav2 집결 중 취소 확인',
                        leader_stopped=st_L, follower_stopped=st_F, returned_home=False, stock_at_pickup=True,
                    )
                gh.abort()
                return CooperativeTransport.Result(
                    success=False, message=msg_gather,
                    leader_stopped=st_L, follower_stopped=st_F, returned_home=False, stock_at_pickup=True,
                )

        # 2~4단계: Isaac 240Hz 폐쇄 사슬 파지·운반·안착
        cid = f'{self._session}-{next(self._ids)}'
        ev = threading.Event()
        with self._lock:
            self._waiting[cid] = [ev, None, gh]

        verb = 'start_nav2' if nav2_ready else 'start'
        body = (
            f'{verb} {g.task_id} {g.leader_id} {g.follower_id} '
            f'{g.pickup_location} {g.receiving_location} {g.leader_home} {g.follower_home}'
        )
        self._pub.publish(String(data=f'{cid} {body}'))
        self.get_logger().info(f'→ Isaac coop: {cid} {body}')

        res_info, stop_sent = self._wait_isaac_phase(cid, gh, ev, timeout, stop_timeout)
        if res_info is None:
            msg = 'Isaac 협동 정지 응답 시간 초과' if stop_sent else f'Isaac 협동 응답 시간 초과 ({timeout:.0f}s)'
            self.get_logger().error(f'{cid} {msg}')
            gh.abort()
            return CooperativeTransport.Result(
                success=False, message=msg,
                leader_stopped=False, follower_stopped=False, returned_home=False, stock_at_pickup=False,
            )

        # 5단계: Nav2 병렬 충전소 복귀 (start_nav2 모드에서 수령 거치대 안착 및 중앙 복도 이탈 직후)
        if nav2_ready and res_info.get('nav2_return') and not gh.is_cancel_requested:
            gh.publish_feedback(Feedback(phase=Feedback.RETURNING, leader_stopped=False, follower_stopped=False))
            time.sleep(0.6)  # 팔 접기(_HOME) 시작 안정화
            self._sync_nav2_return_handoff((g.leader_id, g.follower_id))
            locs = load_locations()
            l_pose = location_xyyaw(locs, g.leader_home)
            f_pose = location_xyyaw(locs, g.follower_home)
            self.get_logger().info(
                f'Nav2 협동 충전소 복귀 시작: {g.leader_id}->{g.leader_home}, {g.follower_id}->{g.follower_home}'
            )
            ok_ret, msg_ret, st_L, st_F = self._drive_pair_nav2(
                gh, g.leader_id, g.follower_id, l_pose, f_pose,
                nav_timeout=self._nav_timeout, loc_L=g.leader_home, loc_F=g.follower_home,
                stagger_follower_s=10.0,
            )
            if gh.is_cancel_requested or msg_ret == 'canceled':
                gh.canceled()
                return CooperativeTransport.Result(
                    success=False, message='Nav2 충전소 복귀 중 취소 확인',
                    leader_stopped=st_L, follower_stopped=st_F, returned_home=False, stock_at_pickup=False,
                )
            if not ok_ret:
                gh.abort()
                return CooperativeTransport.Result(
                    success=False, message=msg_ret,
                    leader_stopped=st_L, follower_stopped=st_F, returned_home=False, stock_at_pickup=False,
                )
            gh.succeed()
            return CooperativeTransport.Result(
                success=True,
                message='Nav2 집결 · 240Hz 폐쇄사슬 범퍼 안착 · Nav2 충전소 복귀 완료',
                leader_stopped=True,
                follower_stopped=True,
                returned_home=True,
                stock_at_pickup=False,
            )

        res = CooperativeTransport.Result(
            success=bool(res_info['ok'] and not gh.is_cancel_requested),
            message=res_info['message'],
            leader_stopped=res_info['leader_stopped'],
            follower_stopped=res_info['follower_stopped'],
            returned_home=res_info['returned_home'],
            stock_at_pickup=res_info['stock_at_pickup'],
        )
        if gh.is_cancel_requested:
            gh.canceled()
        elif res.success:
            gh.succeed()
        else:
            gh.abort()
        return res

    def _on_result(self, msg: String):
        parts = msg.data.strip().split(' ', 6)
        if len(parts) < 2:
            return
        cid, kind = parts[0], parts[1]
        with self._lock:
            slot = self._waiting.get(cid)
            if slot is None:
                return
            gh = slot[2]
            if kind == 'phase' and len(parts) >= 5:
                try:
                    phase_val = int(parts[2])
                except ValueError:
                    return
                gh.publish_feedback(Feedback(
                    phase=phase_val,
                    leader_stopped=_b(parts[3]),
                    follower_stopped=_b(parts[4]),
                ))
                return
            if kind == 'nav2_return' and len(parts) >= 6:
                note = parts[6] if len(parts) >= 7 else '수령 거치대 안착 완료'
                slot[1] = {
                    'ok': True,
                    'nav2_return': True,
                    'leader_stopped': _b(parts[2]),
                    'follower_stopped': _b(parts[3]),
                    'returned_home': False,
                    'stock_at_pickup': _b(parts[5]),
                    'message': note,
                }
                slot[0].set()
                self.get_logger().info(f'← Isaac coop (Nav2 복귀 인계): {msg.data}')
                return
            if kind in ('ok', 'fail') and len(parts) >= 6:
                note = parts[6] if len(parts) >= 7 else ('협동 운반 완료' if kind == 'ok' else '협동 운반 실패')
                slot[1] = {
                    'ok': kind == 'ok',
                    'nav2_return': False,
                    'leader_stopped': _b(parts[2]),
                    'follower_stopped': _b(parts[3]),
                    'returned_home': _b(parts[4]),
                    'stock_at_pickup': _b(parts[5]),
                    'message': note,
                }
                slot[0].set()
                self.get_logger().info(f'← Isaac coop: {msg.data}')


def main():
    rclpy.init()
    node = CooperativeBridgeServer()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
