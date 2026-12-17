"""One operator decision for one stopped manipulation attempt."""

from dataclasses import dataclass
import time
from uuid import uuid4

from repair_interfaces.msg import OperatorRecovery, RobotState


PICK = frozenset(('detect_pick', 'toolbox_return_pick', 'retail_pick', 'supply', 'cleanup_pick'))
PLACE = frozenset(('place', 'retail_place', 'drop'))


@dataclass
class Pending:
    message: OperatorRecovery
    load_before: str
    recorded_at: float
    decision: str = ''


class OperatorRecoveries:
    def __init__(self, node):
        self.node = node
        self.pending = {}

    def snapshot(self):
        with self.node.lock:
            return [entry.message for entry in self.pending.values() if not entry.decision]

    def _safe(self, robot, entry, decision):
        n = self.node
        message = entry.message
        runtime = robot.runtime_preflight
        if n.estop or robot.yield_req or robot.task_id != message.task_id or not robot.online():
            return False
        zones = n.reservations.zone_snapshot()
        if (robot.location != message.location
                or n.reservations.snapshot().get(message.location) != robot.id
                or any(zones.get(zone) not in (None, f'{robot.id}:manip')
                       for zone in n.reservations.place_zones.get(message.location, ()))):
            return False
        if robot.control_override not in ('', 'QUARANTINED') or not robot.recovery_idle():
            return False
        if not runtime.recovery_ready(entry.recorded_at):
            return False
        if decision == 'retry':
            item = message.item if entry.load_before == 'tray' else ''
            return runtime.recovery_load_matches(entry.load_before, item)
        return True

    def decide(self, robot_id, token, decision, confirmed):
        n = self.node
        with n.lock:
            entry = self.pending.get(robot_id)
            if not entry or entry.message.token != token or entry.decision:
                return False, '', 'STALE', '이미 처리되었거나 만료된 복구 요청입니다'
            if decision not in ('complete', 'retry', 'cancel'):
                return False, '', 'INVALID', '지원하지 않는 복구 명령입니다'
            if decision == 'complete' and (not confirmed or not entry.message.manual_allowed):
                return False, '', 'UNSAFE', '물체·팔·주변 안전 확인과 지원되는 단계가 필요합니다'
            if decision == 'retry' and (not confirmed or not entry.message.retry_allowed):
                return False, '', 'UNSAFE', '이 단계의 재시도가 허용되고 주변 안전을 확인해야 합니다'
            if decision != 'cancel':
                if not self._safe(n.robots[robot_id], entry, decision):
                    reason = '예약, 정지 또는 팔 수납 상태가 확인되지 않았습니다'
                    if decision == 'retry':
                        reason += ' · 재시도 전 적재 상태도 확인하세요'
                    return False, '', 'UNSAFE', reason
            entry.decision = decision
            return True, entry.message.task_id, 'OK', '복구 요청을 접수했습니다'

    def wait(self, task, robot, kind, item, stage, *, manual=True, retry=True):
        n = self.node
        if (not robot.recovery_terminal or robot.runtime_preflight is None
                or getattr(n.mover, 'name', '') != 'reservations' or n.estop
                or kind not in PICK | PLACE | {'table_scan'} or not (manual or retry)
                or not robot.location or n.reservations.snapshot().get(robot.location) != robot.id):
            return ''
        if kind in PICK:
            before = 'empty'
            instruction = '지정 품목이 로봇 트레이에 안전하게 안착했는지 직접 확인하세요.'
        elif kind in PLACE:
            before = 'tray'
            instruction = '품목이 지정 목적지에 배치되고 로봇에서 분리됐는지 확인하세요.'
        else:
            before, manual = 'empty', False
            instruction = '시야와 트레이의 장애물을 확인한 후 관측을 다시 시도하세요.'
        entry = Pending(OperatorRecovery(
            token=uuid4().hex, task_id=task.id, robot_id=robot.id, item=item, stage=stage,
            location=robot.location, reason=robot.last_message or '실행부 실패 응답',
            instruction=instruction, manual_allowed=manual, retry_allowed=retry,
        ), before, time.monotonic())
        with n.lock:
            robot.state = RobotState.WAIT_OPERATOR
            robot.control_override = 'QUARANTINED'
            self.pending[robot.id] = entry
        n.events.warn(f'작업자 확인이 필요합니다 · {stage} · {entry.message.reason}',
                      robot_id=robot.id, task_id=task.id, category='recovery')
        try:
            while True:
                with n.lock:
                    if task.cancel_event.is_set() or entry.decision == 'cancel':
                        robot.arm_safe = False
                        robot.state = RobotState.FAILED
                        task.cancel_event.set()
                        return 'cancel'
                    decision = entry.decision
                    if decision:
                        if self._safe(robot, entry, decision):
                            robot.arm_safe = True
                            robot.control_override = ''
                            robot.state = RobotState.WAITING
                            n.reservations.unlock_zones(f'{robot.id}:manip')
                            label = 'MANUAL_SUCCESS' if decision == 'complete' else 'MANUAL_RETRY'
                            n.events.info(f'{label} · {stage} · {entry.message.token}',
                                          robot_id=robot.id, task_id=task.id, category='recovery')
                            return decision
                        entry.decision = ''
                        entry.message.token = uuid4().hex
                task.cancel_event.wait(0.2)
        finally:
            with n.lock:
                self.pending.pop(robot.id, None)
