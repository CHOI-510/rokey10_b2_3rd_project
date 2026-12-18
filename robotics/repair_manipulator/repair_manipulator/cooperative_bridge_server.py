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
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import CooperativeTransport, MoveTo
from std_msgs.msg import String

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
            return cli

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

    def _drive_pair_nav2(
        self,
        gh,
        leader_id: str,
        follower_id: str,
        goal_L: Tuple[float, float, float],
        goal_F: Tuple[float, float, float],
        nav_timeout: float = 240.0,
    ) -> Tuple[bool, str, bool, bool]:
        """두 로봇에 병렬로 Nav2 MoveTo 액션을 보내고 완료/취소/실패를 동기 감시한다.

        반환: (성공, 메시지, leader_stopped, follower_stopped).
        stopped 는 그 로봇의 MoveTo 가 종결 결과를 돌려줬거나(서버가 정지 후 결과 반환) goal 이 수락되지 않아
        움직인 적이 없을 때만 True. 결과를 못 받은 채 시간이 끝나면 False 로 돌려 관제가 격리하게 한다.
        """
        cli_L = self._get_move_client(leader_id)
        cli_F = self._get_move_client(follower_id)

        mL = MoveTo.Goal(x=float(goal_L[0]), y=float(goal_L[1]), yaw=float(goal_L[2]))
        mF = MoveTo.Goal(x=float(goal_F[0]), y=float(goal_F[1]), yaw=float(goal_F[2]))
        sub_L = cli_L.send_goal_async(mL)
        sub_F = cli_F.send_goal_async(mF)

        t_accept = time.monotonic() + 8.0
        while not (sub_L.done() and sub_F.done()):
            if gh.is_cancel_requested or time.monotonic() >= t_accept:
                break
            time.sleep(0.04)

        hL = sub_L.result() if sub_L.done() else None
        hF = sub_F.result() if sub_F.done() else None
        if hL is None or hF is None or not hL.accepted or not hF.accepted:
            stopped = []
            for h, sub in ((hL, sub_L), (hF, sub_F)):
                if h is not None and h.accepted:
                    h.cancel_goal_async()
                    stopped.append(self._wait_terminal(h, 10.0))
                else:
                    # 응답 없음(sub 미완료)은 수락됐을 수도 있으므로 정지로 보지 않는다
                    stopped.append(sub.done())
            msg = 'canceled' if gh.is_cancel_requested else (
                f'Nav2 MoveTo goal 거절 ({leader_id}={bool(hL and hL.accepted)}, {follower_id}={bool(hF and hF.accepted)})')
            return False, msg, stopped[0], stopped[1]

        res_L = hL.get_result_async()
        res_F = hF.get_result_async()
        deadline = time.monotonic() + nav_timeout
        cancel_sent = False

        while not (res_L.done() and res_F.done()):
            now = time.monotonic()
            if gh.is_cancel_requested and not cancel_sent:
                gh.publish_feedback(Feedback(phase=Feedback.STOPPING, leader_stopped=False, follower_stopped=False))
                if not res_L.done():
                    hL.cancel_goal_async()
                if not res_F.done():
                    hF.cancel_goal_async()
                cancel_sent = True
                deadline = now + 12.0
            for done_fut, peer_fut, peer_h in ((res_L, res_F, hF), (res_F, res_L, hL)):
                if done_fut.done() and not cancel_sent:
                    r = done_fut.result()
                    if r.status != GoalStatus.STATUS_SUCCEEDED or not r.result.success:
                        if not peer_fut.done():
                            peer_h.cancel_goal_async()
                        cancel_sent = True
                        deadline = min(deadline, now + 10.0)
            if now >= deadline:
                if not cancel_sent:
                    if not res_L.done():
                        hL.cancel_goal_async()
                    if not res_F.done():
                        hF.cancel_goal_async()
                    cancel_sent = True
                    deadline = now + 5.0
                    continue
                return False, 'Nav2 MoveTo 시간 초과 · 정지 결과 미수신', res_L.done(), res_F.done()
            time.sleep(0.05)

        if gh.is_cancel_requested:
            return False, 'canceled', True, True
        rL, rF = res_L.result(), res_F.result()
        ok_L = (rL.status == GoalStatus.STATUS_SUCCEEDED and bool(rL.result.success))
        ok_F = (rF.status == GoalStatus.STATUS_SUCCEEDED and bool(rF.result.success))
        if ok_L and ok_F:
            return True, 'ok', True, True
        return False, f'Nav2 MoveTo 실패 ({leader_id}={ok_L}, {follower_id}={ok_F})', True, True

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
                gh, g.leader_id, g.follower_id, leader_stage, follower_stage, nav_timeout=self._nav_timeout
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
            locs = load_locations()
            l_pose = location_xyyaw(locs, g.leader_home)
            f_pose = location_xyyaw(locs, g.follower_home)
            self.get_logger().info(
                f'Nav2 협동 충전소 복귀 시작: {g.leader_id}->{g.leader_home}, {g.follower_id}->{g.follower_home}'
            )
            ok_ret, msg_ret, st_L, st_F = self._drive_pair_nav2(
                gh, g.leader_id, g.follower_id, l_pose, f_pose, nav_timeout=self._nav_timeout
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
