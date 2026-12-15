"""ASSIST (워셔액 · 엔진오일 보충): gripper + suction 동시 확보.

gripper 는 판매대 공급 → 작업장 pour 위치, suction(robot3)은 작업장 bonnet 위치로. 도착 · 정지 → 구역 잠금 →
bonnet_open 확인 → pour 확인 → gripper 퇴각 확인 → bonnet_close → 해제 → 두 대 복귀.
보닛을 연 채 실패 · 취소되면 흡착을 풀지 않고(QUARANTINED + 구역 잠금 유지) 실행부 안전 확인을 기다린다.
"""
import threading

from repair_interfaces.msg import RobotState, TaskState

from .scenario_fsm import Aborted, Cancelled, ScenarioRunner
from .task_manager import Step

KINDS = {'WASHER_REFILL': 'washer_fluid', 'ENGINE_OIL_REFILL': 'engine_oil'}


class AssistRunner(ScenarioRunner):
    """robots = [gripper, suction]"""

    def start(self):
        self.task.state = TaskState.WORKING
        threading.Thread(target=self._run_safe, daemon=True).start()

    def _run(self):
        n, t = self.node, self.task
        gripper, suction = self.robots
        item = t.items[0]
        wp = n.locs['workplaces'][t.workplace]
        shelf = n.locs['items'][item]['pick_from']
        skill = n.locs['items'][item]['supply_skill']
        lane = f'lane_{t.workplace}'
        locked = False
        try:
            mover = n.mover
            if getattr(mover, 'cooperative', None) and 'ASSIST' in (mover.cooperative.get('tasks') or {}):
                ok, why = mover.gather(self.robots, self._check, 'ASSIST')          # RMF 집결 (작업별 stage)
                if not ok:
                    raise Aborted(f'ASSIST 집결 실패 · {why}')
            ok = self._phase([
                (gripper, item, [Step('move', shelf), Step('supply', item, skill, shelf), Step('move', wp['pour'])],
                 True, True),
                (suction, item, [Step('move', wp['bonnet'])], False, True)])            # 동시 이동 · 도착 · 정지
            if t.cancel_event.is_set():
                raise Cancelled()
            if not ok:
                raise Aborted('ASSIST 이동 · 공급 실패')
            ok, why = self._lock(lane)
            if not ok:
                raise Aborted(f'구역 잠금 실패 · {why}')
            locked = True
            self._check()
            suction.holding = 'bonnet'      # 열기 명령 직전부터 점유 (도중 실패 = 반쯤 열림일 수 있음 → 흡착 해제 금지)
            code, _ = self.manip_call(suction, 'bonnet_open', '', wp['bonnet'])
            if code == 'UNSUPPORTED':       # 실행부 없음 = 팔이 움직이지 않음 → 점유 아님
                suction.holding = ''
            if code != 'OK':
                raise Aborted(f'bonnet_open 실패 ({code})')
            self._step(gripper, 'pour', item, wp['pour'])
            gripper.holding = ''
            retreat = n.locs['locations'][wp['tray']].get('wait') or wp['park'][0]     # 잠긴 진입로 밖
            self._exec(gripper, Step('move', retreat))      # 퇴각 확인 (도착 · 정지)
            self._step(suction, 'bonnet_close', '', wp['bonnet'])
            suction.holding = ''
            self._unlock(lane)
            locked = False
            self._release([gripper, suction], '완료')
            self._finish(TaskState.SUCCESS, f'ASSIST 완료 · {item} 보충')
        except Cancelled:
            self._abort(suction, gripper, locked, '취소됨', TaskState.CANCELED)
        except Aborted as e:
            self._abort(suction, gripper, locked, str(e), TaskState.FAILED)
        finally:
            for r in self.robots:
                r.guard = None
                if r.control_override != 'QUARANTINED':
                    r.task_id = ''

    def _step(self, robot, skill, item, loc):
        self._check()
        code, _ = self.manip_call(robot, skill, item, loc)
        if code != 'OK':
            raise Aborted(f'{skill} 실패 ({code})')

    def _lock(self, lane):
        n, t = self.node, self.task
        evac = getattr(n, 'evac', None)
        if evac is not None and evac.enabled():
            ok, why = evac.clear([lane], t.id, exclude={r.id for r in self.robots})
            if not ok:
                return False, why
        ok, why = n.reservations.lock_zones([lane], t.id, [r for r in n.robots.values() if r not in self.robots])
        if not ok and evac is not None:
            threading.Thread(target=evac.restore, args=(t.id,), daemon=True).start()
        n.events.info(f'구역 잠금 {lane}' if ok else f'구역 잠금 실패 {lane}: {why}', task_id=t.id, category='zone')
        return ok, why

    def _unlock(self, lane):
        n, t = self.node, self.task
        n.reservations.unlock_zones(t.id)
        n.events.info(f'구역 해제 {lane}', task_id=t.id, category='zone')
        evac = getattr(n, 'evac', None)
        if evac is not None:
            threading.Thread(target=evac.restore, args=(t.id,), daemon=True).start()

    def _abort(self, suction, gripper, locked, note, state):
        n, t = self.node, self.task
        if suction.holding == 'bonnet':
            suction.control_override = 'QUARANTINED'           # 보닛 유지 중 → 흡착 해제 안 함 · 구역 잠금 유지
            suction.hold_holder = t.id
            n.events.error('보닛 유지 중 실패 · 흡착 해제 안 함 · 실행부 안전 확인 대기 (확인 후 소환으로 해제)',
                           robot_id=suction.id, task_id=t.id, category='control')
            robots = [gripper] if gripper.control_override != 'QUARANTINED' and not gripper.holding else []
        else:
            if locked:
                self._unlock(f'lane_{t.workplace}')
            robots = [r for r in self.robots if r.control_override != 'QUARANTINED' and not r.holding]
        if robots:
            self._release(robots, note)
        self._finish(state, note if state == TaskState.CANCELED else f'{note} · 확인 필요')
