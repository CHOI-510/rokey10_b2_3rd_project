"""소환 실행: 기존 SummonRunner 에 DB 이동 시간 기록과 RMF 의 비상정지 규칙을 더한다.

task_steps 에 task_id 'SUMMON' 으로 남으므로 reservations ↔ rmf 의 이동 시간을 같은 표에서 비교한다.
"""
import time

from repair_interfaces.msg import RobotState

from .scenario_fsm import Cancelled, SummonRunner


class TimedSummonRunner(SummonRunner):
    def __init__(self, node, robot, location):
        super().__init__(node, robot, location)
        self.estop_generation = node.estop_generation

    def _run(self):
        r, started = self.robot, time.time()
        if getattr(self.node.mover, 'manages_summon', False):
            self._run_rmf()
        else:
            super()._run()
        if self.node.db is not None:
            self.node.db.step('SUMMON', r.id, f'{self.node.mover.name} 소환 {self.location}',
                              r.location == self.location, started, time.time())

    def _run_rmf(self):
        """비상정지로 취소한 RMF 소환은 해제 뒤 다시 보내지 않는다 (작업자가 다시 요청)."""
        r = self.robot

        def check():
            if self.node.estop or self.estop_generation != self.node.estop_generation:
                raise Cancelled()

        try:
            arrived = self.node.mover.go(r, self.location, check)
        except Cancelled:
            arrived = False
        idle = RobotState.CHARGING if self.location == r.home else RobotState.WAITING
        with self.node.lock:
            r.set_idle_after_transport(idle if arrived else RobotState.FAILED)
