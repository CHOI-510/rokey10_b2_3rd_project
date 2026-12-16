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
    def __init__(self, node, task, pair, pickup, receiving, task_type='BUMPER_SUPPLY', reserve=False):
        self.node, self.task, self.pair = node, task, pair
        self.task_type = task_type
        self.reserve = reserve          # True: 대피 · 예약을 이 실행기가 직접 한다 (Ops 경로)
        self.supply = self.task_type == 'BUMPER_SUPPLY'
        leader, follower = pair
        self.goal = CooperativeTransport.Goal(
            task_id=task.id, leader_id=leader.id, follower_id=follower.id,
            pickup_location=pickup, receiving_location=receiving,
            leader_home=leader.home, follower_home=follower.home)
        self.stop_reason = ''
        self.phase = 0
        self.hold_reason = ''
        self.pickup, self.receiving = pickup, receiving
        # L3-C (move_backend:=rmf · cooperative:=true): RMF 집결 · 위치 재동기화를 맡을 backend · 아니면 None
        self.rmf = node.mover if getattr(node.mover, 'cooperative', None) else None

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

    def _check(self):
        if self.task.cancel_event.is_set() or self.node.estop:
            raise RuntimeError('취소 또는 비상정지')

    def _rmf_prepare(self) -> bool:
        """L3-C: RMF 로 두 대를 집결 지점에 보내 정지를 확인한 뒤 협동 구역을 잠그고 lane 닫힘(ack)을 기다린다.
        실행기의 집결 단계는 같은 자리 MoveTo 라 바로 끝난다. 실패하면 작업을 닫고 False."""
        n, t, mover = self.node, self.task, self.rmf
        t.step = '집결 (RMF)'
        extra = () if self.task_type == 'BUMPER_SUPPLY' else (self.task_type,)      # 기본 협동은 기존 호출 모양 그대로
        ok, why = mover.gather(self.pair, self._check, *extra)
        zones = (mover.route_zones_for(self.task_type, t.workplace) if hasattr(mover, 'route_zones_for')
                 else mover.cooperative['route_zones'])
        if ok:
            ok, why = self._evacuate(zones)
        if ok:
            with n.lock:
                ok = n.reservations.acquire_transport(t.id, self.pickup, self.receiving, self.pair,
                                                      n.robots.values(), zones)
            why = '' if ok else '협동 픽업·수령 구역 또는 복귀 장소 사용 중'
        if ok and not mover.wait_lanes_closed():
            ok, why = False, 'RMF lane 닫힘 확인 실패'
        if ok:
            return True
        with n.lock:
            state = TaskState.CANCELED if t.cancel_event.is_set() or n.estop else TaskState.FAILED
            self._finish(state, f'RMF 집결 실패 · {why}', restock=True)
        return False

    def _evacuate(self, zones):
        """경로 구역 안 다른 로봇을 refuge 로 대피 (켜져 있을 때) → (ok, 이유)."""
        n = self.node
        evac = getattr(n, 'evac', None)
        if evac is None or not evac.enabled() or not zones:
            return True, ''
        return evac.clear(zones, self.task.id, exclude={r.id for r in self.pair})

    def _reserve(self) -> bool:
        """Ops 경로(reservations 백엔드): 대피 → 픽업 · 수령 · 경로 구역 예약. 실패하면 작업을 닫는다."""
        n, t = self.node, self.task
        policy = getattr(n, 'policy', {}).get('cooperative', {}).get('tasks', {}).get(self.task_type, {})
        zones = list((policy.get('route_zones') or {}).get(t.workplace, []))
        ok, why = self._evacuate(zones)
        if ok:
            with n.lock:
                ok = n.reservations.acquire_transport(t.id, self.pickup, self.receiving, self.pair,
                                                      n.robots.values(), zones)
            why = '' if ok else '협동 픽업·수령 구역 또는 복귀 장소 사용 중'
        if not ok:
            with n.lock:
                self._finish(TaskState.FAILED, f'협동 준비 실패 · {why}', restock=self.supply)
        return ok

    def run(self):
        n, t = self.node, self.task
        client = n.cooperative_client
        handle = None
        response = None
        try:
            if self.rmf is not None and not self._rmf_prepare():
                return
            if self.rmf is None and self.reserve and not self._reserve():
                return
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
                        if self.rmf is None:
                            self._complete(result.result())
                            return
                        response = result.result()
                        break
                    if handle is not None and self.stop_reason and now >= next_cancel:
                        try:
                            handle.cancel_goal_async()
                        except Exception as ex:
                            n.events.warn(f'협동 정지 요청 실패: {ex}', task_id=t.id)
                        next_cancel = now + 1.0
                time.sleep(0.05)
            if response is not None:                   # L3-C: 정지 확인에 시간이 걸리므로 관제 lock 밖에서
                places = {r.id: self.rmf.resync_external(r) for r in self.pair}
                with n.lock:
                    self._complete(response, places)
        except Exception as ex:
            with n.lock:
                if handle is not None and handle.accepted:
                    try:
                        handle.cancel_goal_async()
                    except Exception as cancel_error:
                        n.events.warn(f'협동 정지 요청 실패: {cancel_error}', task_id=t.id)
                self._hold(f'협동 실행 오류: {ex}')

    def _complete(self, response, places=None):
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
                     returned_home=result.returned_home, places=places)

    def _finish(self, state, note, restock=False, returned_home=False, places=None):
        """places: L3-C 위치 재동기화 결과 {robot_id: 장소 · 모르면 ''} · 있으면 실행기 보고 대신 이걸 따른다."""
        n, t = self.node, self.task
        if restock and self.supply:
            n.inventory.put(FRONT_BUMPER, persist=lambda stock: n.db.finish_task(t, STATE_NAME[state], note, stock))
        else:
            n.db.finish_task(t, STATE_NAME[state], note)
        if places is not None:
            away = {r.id: places.get(r.id) or '?' for r in self.pair if places.get(r.id) != r.home}
            if returned_home and away:
                n.events.warn(f'실행기는 복귀 완료를 알렸지만 실제 위치 {away}', task_id=t.id)
            returned_home = returned_home and not away
        n.reservations.release_transport(t.id, self.pair, returned_home)
        evac = getattr(n, 'evac', None)
        if evac is not None:
            threading.Thread(target=evac.restore, args=(t.id,), daemon=True).start()   # 구역 해제 뒤 대피 로봇 복귀 · 작업 재개
        for r in self.pair:
            if places is not None:
                r.location = places.get(r.id, '')
                if r.location:                           # 확인된 실제 자리만 남긴다
                    n.reservations.release_all(r.id, keep=r.location)
                    n.reservations.try_acquire(r.location, r.id)
            elif returned_home:
                r.location = r.home
            r.task_id = ''
            # ESTOP 해제 시에도 이전 협동 실행 상태로 돌아가지 않게 한다.
            idle = RobotState.CHARGING if r.location == r.home else RobotState.WAITING
            r.set_idle_after_transport(idle)
        t.state, t.step = state, note
        level = n.events.info if state == TaskState.SUCCESS else n.events.warn
        level(f'협동 작업 {STATE_NAME[state]} · {note}', task_id=t.id)
