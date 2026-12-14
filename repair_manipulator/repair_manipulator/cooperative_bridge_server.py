"""협동 운반 브리지 서버 (PC A) → /cooperative_transport · PR #37 관제 ↔ PR #36 Isaac 연동.

Isaac Sim(Python 3.11)은 repair_interfaces 를 import 못 하므로,
pick_place_server / equipment_bridge_server 와 동일하게 ROS 액션 ↔ 표준 문자열(std_msgs/String)만 번역한다.

  관제 ──CooperativeTransport──▶ cooperative_bridge_server ──/coop_cmd (String)──▶ Isaac
                                                           ◀──/coop_result (String)──

프로토콜:
  coop_cmd:
    "<cid> start <task_id> <leader_id> <follower_id> <pickup> <receiving> <leader_home> <follower_home>"
    "<cid> stop"
  coop_result:
    "<cid> phase <phase_uint8> <leader_stopped_0_1> <follower_stopped_0_1>"
    "<cid> ok <leader_stopped_0_1> <follower_stopped_0_1> <returned_home_0_1> <stock_at_pickup_0_1> [메시지]"
    "<cid> fail <leader_stopped_0_1> <follower_stopped_0_1> <returned_home_0_1> <stock_at_pickup_0_1> [메시지]"
"""
import itertools
import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import CooperativeTransport
from std_msgs.msg import String

from repair_common import names

Feedback = CooperativeTransport.Feedback


def _b(token: str) -> bool:
    return token.strip().lower() in ('1', 'true', 'yes', 'ok')


class CooperativeBridgeServer(Node):
    def __init__(self):
        super().__init__('cooperative_bridge_server')
        self.declare_parameter('timeout', 600.0)
        self.declare_parameter('stop_timeout', 25.0)
        cb = ReentrantCallbackGroup()
        self._session = f'{(int(time.time()) ^ os.getpid()) & 0xffff:04x}'
        self._ids = itertools.count(1)
        self._lock = threading.Lock()
        self._busy = False
        self._waiting = {}  # cid -> [Event, result_dict_or_None, goal_handle]

        self._pub = self.create_publisher(String, names.COOP_CMD, 10)
        self.create_subscription(String, names.COOP_RESULT, self._on_result, 20, callback_group=cb)
        self._server = ActionServer(
            self,
            CooperativeTransport,
            names.COOPERATIVE_TRANSPORT,
            execute_callback=self._execute,
            goal_callback=self._admit,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb,
        )
        self.get_logger().info(
            f'협동 운반 bridge 대기 · {names.COOPERATIVE_TRANSPORT} ({names.COOP_CMD} ↔ {names.COOP_RESULT})'
        )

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

        cid = f'{self._session}-{next(self._ids)}'
        ev = threading.Event()
        with self._lock:
            self._waiting[cid] = [ev, None, gh]

        body = (
            f'start {g.task_id} {g.leader_id} {g.follower_id} '
            f'{g.pickup_location} {g.receiving_location} {g.leader_home} {g.follower_home}'
        )
        self._pub.publish(String(data=f'{cid} {body}'))
        self.get_logger().info(f'→ Isaac coop: {cid} {body}')

        timeout = float(self.get_parameter('timeout').value)
        stop_timeout = float(self.get_parameter('stop_timeout').value)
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

        if res_info is None:
            msg = 'Isaac 협동 정지 응답 시간 초과' if stop_sent else f'Isaac 협동 응답 시간 초과 ({timeout:.0f}s)'
            self.get_logger().error(f'{cid} {msg}')
            gh.abort()
            return CooperativeTransport.Result(
                success=False,
                message=msg,
                leader_stopped=False,
                follower_stopped=False,
                returned_home=False,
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
            if kind in ('ok', 'fail') and len(parts) >= 6:
                note = parts[6] if len(parts) >= 7 else ('협동 운반 완료' if kind == 'ok' else '협동 운반 실패')
                slot[1] = {
                    'ok': kind == 'ok',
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
    ex = MultiThreadedExecutor(num_threads=3)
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
