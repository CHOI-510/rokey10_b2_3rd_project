"""관제와 협동 실행기 사이의 제어권 인계."""
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from repair_interfaces.action import CooperativeTransport
from repair_interfaces.msg import RobotState, TaskState

from repair_common.names import FRONT_BUMPER

from .scenario_fsm import STATE_NAME

Feedback = CooperativeTransport.Feedback
PHASES = {
    Feedback.GATHERING: '집결',
    Feedback.TRANSPORTING: '협동 운반',
    Feedback.SEATING: '안착 확인',
    Feedback.RETREATING: '양쪽 퇴각',
    Feedback.RETURNING: '두 대 복귀',
    Feedback.STOPPING: '양쪽 정지 확인 대기',
}


class CooperativeRunner:
    def __init__(self, node, task, pair, pickup, receiving):
        self.node, self.task, self.pair = node, task, pair
        leader, follower = pair
        self.goal = CooperativeTransport.Goal(
            task_id=task.id, leader_id=leader.id, follower_id=follower.id,
            pickup_location=pickup, receiving_location=receiving,
            leader_home=leader.home, follower_home=follower.home)
        self.stop_reason = ''
        self.phase = 0
        self.hold_reason = ''

    def start(self):
        self.task.state = TaskState.WORKING
        self.task.step = 'Leader / Follower 배정 완료'
        threading.Thread(target=self.run, daemon=True).start()

    def _feedback(self, msg):
        f = msg.feedback
        with self.node.lock:
            if self.task.finished():
                return
            if f.phase == Feedback.STOPPING:
                self.phase = Feedback.STOPPING
                prefix = self.hold_reason or '양쪽 정지 확인 대기'
                self.task.step = (f'{prefix} · Leader={f.leader_stopped} '
                                  f'Follower={f.follower_stopped}')
            elif not self.stop_reason and not self.task.cancel_event.is_set() and f.phase in PHASES:
                if self.phase < f.phase:
                    self.phase = f.phase
                    self.task.step = PHASES[f.phase]

    def _stop(self, reason):
        if not self.stop_reason:
            self.stop_reason = reason
            self.task.step = f'{reason} · 양쪽 정지 확인 대기'
            self.node.events.warn(self.task.step, task_id=self.task.id)

    def _hold(self, reason):
        self.hold_reason = self.task.step = f'{reason} · 정지 확인 전 예약 유지'
        self.node.events.error(self.task.step, task_id=self.task.id)

    def run(self):
        n, t = self.node, self.task
        client = n.cooperative_client
        handle = None
        try:
            with n.lock:
                if t.cancel_event.is_set() or n.estop:
                    self._finish(TaskState.CANCELED, '실행 전 취소', restock=True)
                    return
                if not client.server_is_ready():
                    self._finish(TaskState.FAILED, '실행기 연결 없음', restock=True)
                    return
                sent = client.send_goal_async(self.goal, feedback_callback=self._feedback)

            deadline = time.monotonic() + n.cooperative_timeout
            stop_deadline = None
            next_cancel = 0.0
            result = None
            while rclpy.ok():
                now = time.monotonic()
                with n.lock:
                    if t.cancel_event.is_set() or n.estop:
                        self._stop('취소 또는 비상정지')
                    elif not client.server_is_ready():
                        self._stop('협동 실행기 연결 단절')
                    elif now >= deadline:
                        self._stop('협동 실행 시간 초과')
                    if (self.stop_reason or self.phase == Feedback.STOPPING) and stop_deadline is None:
                        stop_deadline = now + n.cooperative_stop_timeout
                    if stop_deadline is not None and now >= stop_deadline:
                        self._stop('양쪽 정지 응답 시간 초과')
                        self._hold('양쪽 정지 응답 시간 초과')
                        stop_deadline = float('inf')

                    if handle is None and sent.done():
                        handle = sent.result()
                        if not handle.accepted:
                            state = TaskState.CANCELED if t.cancel_event.is_set() else TaskState.FAILED
                            self._finish(state, '협동 실행기 요청 거절', restock=True)
                            return
                        result = handle.get_result_async()
                    if result is not None and result.done():
                        self._complete(result.result())
                        return
                    if handle is not None and self.stop_reason and now >= next_cancel:
                        try:
                            handle.cancel_goal_async()
                        except Exception as ex:
                            n.events.warn(f'협동 정지 요청 실패: {ex}', task_id=t.id)
                        next_cancel = now + 1.0
                time.sleep(0.05)
        except Exception as ex:
            with n.lock:
                if handle is not None and handle.accepted:
                    try:
                        handle.cancel_goal_async()
                    except Exception as cancel_error:
                        n.events.warn(f'협동 정지 요청 실패: {cancel_error}', task_id=t.id)
                self._hold(f'협동 실행 오류: {ex}')

    def _complete(self, response):
        result = response.result
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
        if response.status not in terminal or not (result.leader_stopped and result.follower_stopped):
            self._hold('실행기 종료 결과에서 양쪽 정지 미확인')
            return
        if self.task.cancel_event.is_set() or self.node.estop:
            state = TaskState.CANCELED
        elif (not self.stop_reason and response.status == GoalStatus.STATUS_SUCCEEDED and
              result.success and result.returned_home and not result.stock_at_pickup):
            state = TaskState.SUCCESS
        else:
            state = TaskState.FAILED
        self._finish(state, self.stop_reason or result.message,
                     restock=state != TaskState.SUCCESS and result.stock_at_pickup,
                     returned_home=result.returned_home)

    def _finish(self, state, note, restock=False, returned_home=False):
        n, t = self.node, self.task
        if restock:
            n.inventory.put(FRONT_BUMPER, persist=lambda stock: n.db.finish_task(t, STATE_NAME[state], note, stock))
        else:
            n.db.finish_task(t, STATE_NAME[state], note)
        n.reservations.release_transport(t.id, self.pair, returned_home)
        for r in self.pair:
            if returned_home:
                r.location = r.home
            r.task_id = ''
            # ESTOP 해제 시에도 이전 협동 실행 상태로 돌아가지 않게 한다.
            idle = RobotState.CHARGING if r.location == r.home else RobotState.WAITING
            r.set_idle_after_transport(idle)
        t.state, t.step = state, note
        level = n.events.info if state == TaskState.SUCCESS else n.events.warn
        level(f'협동 작업 {STATE_NAME[state]} · {note}', task_id=t.id)
