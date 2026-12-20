"""작업 실행기.

- after_deliver: stay (1차 · 원래 설계) — 운반 로봇이 작업장 대기 칸에서 기다렸다가 정비 완료 시 같은 로봇이 회수.
  return (0.5차 축소판) — 운반 후 복귀, 정비 완료 때 회수 로봇 새로 배정. (task_manager.py)
- 동기화 ① 운반 로봇 전부 놓기 · 대기 칸 도착 → ASSISTING / 동기화 ② 회수 로봇 전부 복귀 → SUCCESS.
- 운반 · 회수 단계마다 로봇 1대 = 스레드 1개. 단계 안에서는 로봇끼리 서로 기다리지 않는다.
- 이동은 node.mover.go() — 기본(reservations)은 장소가 차 있으면 wait 지점에서 대기, rmf 면 RMF 가 교통 정리.
- 단계 실패 → 그 로봇 FAILED (그 자리 유지), 작업 FAILED. 다른 로봇은 자기 일을 마치고 복귀.
- 취소 → 진행 중 goal 취소. 팔이 안전하고 추적 적재가 없는 로봇은 복귀.
- 운반 실패 → 대기 칸에 먼저 도착한 로봇도 충전소로 돌려보낸다.
- 비상정지 이후 팔 동작은 자동 재개하지 않는다.
- 인식 · 집기는 관제가 재시도 (최대 MAX_PICK_RETRY 회).
- 팔 상태가 불확실하면(timeout · stop_unconfirmed · home_failed 등) 재인식 · 재시도 없이 그 로봇 FAILED (확인 필요).
- 운반 중 집기 전에 끝나면(실패 · 취소) 그 품목 재고를 되돌린다.
"""
import threading
import time

from repair_interfaces.msg import RobotState, TaskState

from .scenarios.toolbox_supply import scan_and_pick
from .scenarios import retail_supply

TABLE_RETRY_MAX = 5        # TABLE_FULL: 안전 대기 후 재시도 횟수
TABLE_RETRY_SEC = 5.0
MAX_PICK_RETRY = 2
PICK_RETRY_SEC = 2.0      # 재시도 전 기다림 (1회차 · 2회차는 2배) · 관제 파라미터 pick_retry_sec
POLL = 0.2
STATE_NAME = {TaskState.SUCCESS: 'SUCCESS', TaskState.FAILED: 'FAILED', TaskState.CANCELED: 'CANCELED'}


class Aborted(Exception):
    pass


class Cancelled(Exception):
    pass


class _Retry(Exception):
    pass


def wait_estop_clear(node):
    while node.estop:
        time.sleep(POLL)


class ScenarioRunner:
    def __init__(self, node, task, robots):
        self.node = node
        self.task = task
        self.robots = robots
        self.log = node.events
        self.db = getattr(node, 'db', None)
        self._unparked = set()        # 대기 칸이 남의 것이라 복귀한 로봇 → 회수는 재배정
        self._low_told = False

    def start(self):
        self.task.state = TaskState.WORKING
        threading.Thread(target=self._run_safe, daemon=True).start()

    def _run_safe(self):
        try:
            self._run()
        except Exception as ex:                       # 예상 못 한 오류도 작업 상태로 남긴다
            self._finish(TaskState.FAILED, f'관제 내부 오류: {ex}')

    # ── 작업 전체
    def _run(self):
        t, tm = self.task, self.node.tasks
        caps_profile = getattr(getattr(self.node, 'capabilities', None), 'profile', '')
        retail_delivery = len(t.items) == 1 and retail_supply.uses_retail_pickplace(self.node, t.items[0])
        suction_delivery = (
            bool(t.items)
            and (caps_profile == 'fake_slots' or not caps_profile.startswith('fake'))
            and all(tm.locs['items'].get(item, {}).get('supply_skill') == 'stock_pick' for item in t.items)
        )
        tracked_delivery = retail_delivery or bool(t.toolbox_slots) or suction_delivery
        supply_only = tracked_delivery or (getattr(self.node, 'toolbox_supply_only', False)
                       and bool(t.items) and all(item in ('toolbox_A', 'toolbox_B') for item in t.items))
        stay = tm.after_deliver() == 'stay' and not supply_only
        # 다른 작업 로봇이 쓰고 있는 대기 칸은 빼고 배정 (못 받은 로봇은 복귀 → 회수 때 재배정).
        # 접수 단계에서 정비구역당 1건으로 막지만, 막힌 경로로 들어와도 교착하지 않게 한 번 더.
        owners = self.node.reservations.snapshot()
        mine = set(r.id for r in self.robots)
        slots = iter([p for p in (tm.parks(t) if stay else []) if owners.get(p) in (None, *mine)])
        session_robots = []
        jobs, stayers, rest = [], [], []         # stayers: (로봇, 회수 품목) · rest: 새로 배정할 회수 품목
        staged = (getattr(self.node, 'toolbox_staged', supply_only)
                  and getattr(self.node.mover, 'name', '') == 'reservations'
                  and (getattr(getattr(self.node, 'capabilities', None), 'profile', '') == 'real'
                       or (bool(t.toolbox_slots) and getattr(self.node, 'toolbox_direct_approach', False))))
        toolbox_items = {'toolbox_A', 'toolbox_B'} if staged else set()
        manip = [item not in toolbox_items and not supply_only and self._manip_item(item) for item in t.items]
        if suction_delivery and len(self.robots) == 1:
            r = self.robots[0]
            plan = tm.plan_suction_delivery(t, t.items, r)
            jobs.append((r, list(t.items), plan, True, False))
        else:
            for (r, item), use_manip in zip(zip(self.robots, t.items), manip):
                ret = None if use_manip or supply_only else tm.return_item_of(item)
                park = next(slots, None) if stay and (ret or use_manip) else None
                if retail_delivery:
                    plan = retail_supply.delivery_steps(self.node, t, item, r)
                elif item in toolbox_items:
                    plan = tm.plan_toolbox_delivery(t, item, r, park)
                elif use_manip:
                    plan = tm.plan_deliver_manip(t, item, r, park)
                else:
                    plan = tm.plan_deliver(t, item, r, park)
                jobs.append((r, item, plan, True, park is not None))
                if park:
                    stayers.append((r, ret))
                    if use_manip:
                        session_robots.append(r)
                elif ret:
                    rest.append(ret)

        ok = self._phase(jobs)                   # 동기화 ①
        parked = [(r, ret) for r, ret in stayers if r.task_id == t.id and r.id not in self._unparked]
        rest += [ret for r, ret in stayers if r.id in self._unparked]
        if t.cancel_event.is_set():
            self._release([r for r, _ in parked], '취소')
            return self._finish(TaskState.CANCELED, '취소됨')
        if not ok:
            self._release([r for r, _ in parked], '운반 실패')
            return self._finish(TaskState.FAILED, '운반 실패 · 확인 필요')

        if supply_only:
            sessions = getattr(self.node, 'sessions', None)
            if sessions is not None and not t.toolbox_slots and not retail_delivery and (tracked_delivery or getattr(self.node, 'toolbox_staged', False)):
                sessions.handoff(t.workplace, t.id, t.items, [r.id for r in self.robots])
            return self._finish(TaskState.SUCCESS, '편도 공급 완료 · 충전소 복귀')

        if manip and all(manip):                  # 공급 완료 = 작업 SUCCESS · 대기 로봇은 작업장 세션에 남는다
            sessions = getattr(self.node, 'sessions', None)
            for r in [r for r in session_robots if r.id not in self._unparked]:
                if sessions is not None:
                    sessions.join(t.workplace, r, t.id)
                r.task_id = ''
            if sessions is not None:
                sessions.handoff(t.workplace, t.id, t.items, [r.id for r in self.robots])
            return self._finish(TaskState.SUCCESS, '공급 완료 · 작업장 대기' if session_robots else '공급 완료')
        t.state = TaskState.ASSISTING
        t.step = '작업자 정비 중 (로봇 작업장 대기)' if parked else '작업자 정비 중 (로봇 복귀)'
        self.log.info('운반 완료 · 정비 시작' + (f' · {len(parked)}대 작업장 대기' if parked else ''), task_id=t.id)
        if self.db:
            self.db.task_assisting(t)
        while not t.done_event.wait(POLL):
            if t.cancel_event.is_set():
                self._release([r for r, _ in parked], '취소')
                return self._finish(TaskState.CANCELED, '취소됨')

        pairs = list(parked)
        if rest:
            t.state, t.step = TaskState.ALLOCATING, '회수 로봇 배정 대기'
            robots = self._allocate(len(rest))
            if robots is None:
                self._release([r for r, _ in parked], '취소')
                return self._finish(TaskState.CANCELED, '취소됨')
            pairs += list(zip(robots, rest))
        if pairs:
            t.state = TaskState.WORKING
            if parked:
                self.log.info(f'정비 완료 → 대기 로봇 {len(parked)}대 회수 시작', task_id=t.id)
            ok = self._phase([(r, item, tm.plan_return(t, item, r, workbench_toolbox=item in toolbox_items), False, False)
                              for r, item in pairs])  # 동기화 ②
            if t.cancel_event.is_set():
                return self._finish(TaskState.CANCELED, '취소됨 (트레이 확인 필요)')
            if not ok:
                return self._finish(TaskState.FAILED, '회수 실패 · 확인 필요')
        self._finish(TaskState.SUCCESS, '완료')

    def _release(self, robots, why):
        """대기 칸에 붙잡아 둔 로봇을 충전소로 돌려보낸다 (병렬)."""
        def one(r):
            try:
                self._go_home(r, why)
            finally:
                r.task_id = ''
        threads = [threading.Thread(target=one, args=(r,), daemon=True) for r in robots]
        for th in threads:
            th.start()
        for th in threads:
            th.join()

    def _finish(self, state, step):
        self.task.state, self.task.step = state, step
        level = 'info' if state == TaskState.SUCCESS else 'warn'
        getattr(self.log, level)(f'작업 {STATE_NAME[state]} · {step}', task_id=self.task.id)
        if self.db:
            self.db.task_finished(self.task, STATE_NAME[state], step)

    def _allocate(self, n):
        n_ = self.node
        while not self.task.cancel_event.is_set():
            with n_.lock:
                robots = n_.allocator.pick(n_.robots, n)
                if robots:
                    for r in robots:
                        r.task_id = self.task.id
                        if r.id not in self.task.robot_ids:
                            self.task.robot_ids.append(r.id)
                    return robots
            time.sleep(POLL)
        return None

    def _phase(self, jobs) -> bool:
        results = {}
        threads = [threading.Thread(target=self._run_robot, args=(*job, results), daemon=True) for job in jobs]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        return all(results.values())

    # ── 로봇 1대
    def _run_robot(self, robot, item, steps, deliver, keep, results):
        """keep: 성공하면 작업에 붙잡아 둔다 (작업장 대기 칸 · task_id 유지)."""
        multi = isinstance(item, list)
        remaining = list(item) if multi else [item]
        picked_any = False
        robot.guard = self.task.cancel_event.is_set       # 단계 시작 직전 취소도 잡게 (clients._run)
        try:
            for s in steps:
                self._exec(robot, s)
                if s.kind in ('detect_pick', 'stock_pick', 'toolbox_scan_pick', 'toolbox_return_pick', 'retail_pick', 'supply'):
                    picked_any = True
                    if s.target in remaining:
                        remaining.remove(s.target)
            results[robot.id] = True
        except Cancelled:
            results[robot.id] = False
            robot.guard = None                             # 취소 뒤 복귀 이동은 막지 않게
            if robot.arm_safe and not robot.holding:
                self._go_home(robot, '취소')
            else:
                self._quarantine_arm(robot)
        except Aborted as e:
            results[robot.id] = False
            self.log.error(str(e), robot_id=robot.id, task_id=self.task.id)
        except Exception as e:                         # 예상 못 한 오류 → 그 로봇 FAILED
            results[robot.id] = False
            robot.state = RobotState.FAILED
            self.log.error(f'내부 오류: {e}', robot_id=robot.id, task_id=self.task.id)
        finally:
            if deliver and robot.arm_safe and not robot.holding:
                to_restore = remaining if multi else ([] if picked_any else [item])
                with self.node.lock:
                    for back in to_restore:
                        if self.task.toolbox_slots:
                            self.node.ops.release_slot(self.task, back)
                        else:
                            self.node.inventory.put(back)
            if not (keep and results.get(robot.id)) or robot.id in self._unparked:
                robot.task_id = ''
            robot.guard = None

    def _quarantine_arm(self, robot):
        robot.state = RobotState.FAILED
        robot.control_override = 'QUARANTINED'
        detail = '추적 적재 ' + robot.holding if robot.holding else '팔·물체 상태 미확인'
        preflight = getattr(robot, 'runtime_preflight', None)
        load = preflight.observed_load() if preflight is not None else None
        if load:
            detail += f' · 최근 실행기 상태 {load}'
        reason = getattr(robot, 'last_message', '') or '실행부 상태 확인 필요'
        self.log.error(f'이동 중지 · {detail} · {reason}',
                       robot_id=robot.id, task_id=self.task.id, category='control')

    def _go_home(self, robot, why):
        self.task.step = f'{robot.label}: {why} → 충전소 복귀'
        wait_estop_clear(self.node)
        if self.node.mover.go(robot, robot.home):
            robot.state = RobotState.CHARGING
        else:
            robot.state = RobotState.FAILED

    def _manip_item(self, item) -> bool:
        """이 품목을 ManipTask(supply_skill) 흐름으로 공급하는가 (manip_task 기능이 켜졌고 협동 품목이 아닐 때)."""
        caps = getattr(self.node, 'capabilities', None)
        spec = self.node.locs['items'].get(item, {})
        skill = spec.get('supply_skill')
        return bool(caps and caps.manip_task and skill and skill != 'coop_transport'
                    and not (caps.profile == 'fake_slots' and skill == 'stock_pick')
                    and not (caps.profile == 'real' and skill in caps.legacy_skills))

    def _check(self):
        if self.task.cancel_event.is_set():
            raise Cancelled()
        if self._battery_low():
            raise Cancelled()

    def _battery_low(self) -> bool:
        """작업 중 배터리 부족 → 지금 단계가 끝난 경계에서 안전 종료 후 충전 (취소와 같은 복귀 경로)."""
        floor = float(getattr(self.node, 'battery_safe_min', 0.0))
        low = [r for r in self.robots if floor and r.battery < floor]
        if not low:
            return False
        if not self._low_told:
            self._low_told = True
            self.log.warn(f'배터리 {low[0].battery:.0f}% < {floor:.0f}% · 안전 종료 후 충전', robot_id=low[0].id,
                          task_id=self.task.id, category='task')
            self.task.cancel_event.set()
        return True

    def _wait_yield(self, robot):
        """자동 대피 요청이면 단계 경계에서 일시정지 (대피 · 복귀가 끝나 yield_req 가 풀리면 같은 단계부터 재개)."""
        while True:
            robot.in_step = True
            if not robot.yield_req:
                return
            robot.in_step = False
            self._check()
            time.sleep(POLL)

    def _exec(self, robot, step):
        while True:
            self._wait_yield(robot)
            try:
                self._exec_once(robot, step)
                return
            except _Retry:
                continue
            finally:
                robot.in_step = False

    def _recover_step(self, robot, step):
        recoveries = getattr(self.node, 'operator_recoveries', None)
        if recoveries is None:
            return ''
        kind = step.kind
        manual = not self.task.toolbox_slots and not step.arg.startswith('rack_slot:')
        retry = True
        if kind == 'toolbox_scan_pick':
            # The direct-drive version also owns an unresolved move and cannot be advanced here.
            if self.node.toolbox_direct_approach or robot.location != step.arg or not manual:
                return ''
            kind, retry = 'detect_pick', False
        if kind == 'manip':
            if step.arg != 'table_place':
                return ''
            kind = 'place'
        if kind == 'place' and self.node.worker_tray_approaches.get(robot.location):
            return ''
        return recoveries.wait(self.task, robot, kind, step.target, step.describe(),
                               manual=manual, retry=retry)

    @staticmethod
    def _push_holding(robot, item):
        cur = [x for x in (robot.holding or '').split(',') if x]
        cur.append(item)
        robot.holding = ','.join(cur)

    @staticmethod
    def _pop_holding(robot, item):
        cur = [x for x in (robot.holding or '').split(',') if x]
        if item in cur:
            cur.remove(item)
        elif cur:
            cur.pop()
        robot.holding = ','.join(cur)

    def _record_place(self, robot, step):
        self._pop_holding(robot, step.target)
        if step.arg == 'tray' and step.target in self.task.toolbox_slots:
            self.node.sessions.handoff(self.task.workplace, self.task.id, [step.target], [robot.id])

    def _record_manual_step(self, robot, step):
        if step.kind == 'retail_place':
            retail_supply.record_placement(self.node, self.task, robot, step.target)
        elif step.kind == 'place':
            self._record_place(robot, step)
        elif step.kind == 'manip':
            robot.holding = ''
        else:
            robot.holding = step.target

    def _exec_once(self, robot, step):
        self._check()
        wait_estop_clear(self.node)
        self.task.step = f'{robot.label}: {step.describe()}'
        t0 = time.time()
        generation = getattr(self.node, 'estop_generation', 0)
        robot.recovery_terminal = False
        ok = self._do(robot, step)
        if self.db:
            self.db.step(self.task.id, robot.id, step.describe(), ok, t0, time.time())
        if ok:
            return
        self._check()
        arm_step = step.kind in ('detect_pick', 'stock_pick', 'toolbox_scan_pick', 'toolbox_return_pick',
                                 'toolbox_batch_pick', 'toolbox_batch_return', 'retail_pick', 'retail_place', 'place', 'supply', 'manip')
        if self.node.estop and robot.arm_safe and not robot.holding and not arm_step:
            raise _Retry()                           # 비상정지로 끊김 → 해제 후 같은 단계
        if arm_step and generation == getattr(self.node, 'estop_generation', 0):
            decision = self._recover_step(robot, step)
            if decision == 'cancel':
                raise Cancelled()
            if decision == 'retry':
                raise _Retry()
            if decision == 'complete':
                self._record_manual_step(robot, step)
                return
        robot.state = RobotState.FAILED
        why = '' if robot.arm_safe else ' · 팔 상태 확인 필요'
        if not robot.arm_safe or robot.holding:
            self._quarantine_arm(robot)
        detail = getattr(robot, 'last_message', '') if arm_step else ''
        raise Aborted(f'{step.describe()} 실패{why}' + (f' · {detail}' if detail else ''))

    def _do(self, robot, s) -> bool:
        k = s.kind
        if k == 'move':
            return self.node.mover.go(robot, s.target, self._check)
        if k == 'home':
            ok = self.node.mover.go(robot, s.target, self._check)
            if ok:
                robot.state = RobotState.CHARGING
            return ok
        if k == 'park':
            owner = self.node.reservations.snapshot().get(s.target)
            if owner not in (None, robot.id):            # 다른 로봇 자리 → 트레이를 막고 기다리지 말고 복귀
                self.log.warn(f'{s.target} 사용 중({owner}) → 대기 대신 충전소 복귀 · 회수는 재배정',
                              robot_id=robot.id, task_id=self.task.id)
                self._unparked.add(robot.id)
                ok = self.node.mover.go(robot, robot.home, self._check)
                if ok:
                    robot.state = RobotState.CHARGING
                return ok
            ok = self.node.mover.go(robot, s.target, self._check)
            if ok:
                robot.state = RobotState.WAITING
            return ok
        if k in ('retail_pick', 'retail_place'):
            return retail_supply.execute_step(self, robot, s)
        if k == 'toolbox_scan_pick':
            ok = self._toolbox_scan_pick(robot, s.target, s.arg)
            if ok:
                robot.holding = s.target
            return ok
        if k == 'stock_pick':
            if self.node.capabilities.profile.startswith('fake'):
                ok = self._detect_pick(robot, s.target)
            else:
                from .scenarios.stock_supply import scan_and_pick

                def abort():
                    raise Aborted('STOCK: 비상정지로 스캔 좌표 폐기')

                ok = scan_and_pick(self, robot, s.target, abort)
            if ok:
                self._push_holding(robot, s.target)
            return ok
        if k in ('detect_pick', 'toolbox_return_pick'):
            ok = self._detect_pick(robot, s.target, workbench_toolbox=(k == 'toolbox_return_pick' and (not self.task.toolbox_slots
                or self.node.capabilities.profile == 'isaac_slots')))
            if ok:
                self._push_holding(robot, s.target)
            return ok
        if k in ('supply', 'manip'):
            ok = self._manip(robot, s)
            if ok:
                robot.holding = s.target if s.kind == 'supply' else ''
            return ok
        if k == 'place':
            ok = self._place(robot, s.target, s.arg)
            if ok:
                self._record_place(robot, s)
            return ok
        if k == 'restock':
            self.node.inventory.put(s.target)
            return True
        raise Aborted(f'알 수 없는 단계 {k}')

    def _place(self, robot, item, preset):
        node = self.node
        loc = robot.location
        profile = getattr(node, 'worker_tray_approaches', {}).get(loc)
        if not (profile and preset == 'tray' and item in ('toolbox_A', 'toolbox_B')
                and getattr(node, 'toolbox_staged', False)):
            return robot.place(item, preset)
        if (getattr(node.mover, 'name', '') != 'reservations' or len(node.robots) != 1
                or node.reservations.snapshot().get(loc) != robot.id):
            robot.last_message = 'worker_tray_mobile_reservation_unavailable'
            return False
        zones = profile.get('zones') or []
        if not zones or not node.ops.begin(robot, 'worker_tray_mobile', loc, self.task.id, extra_zones=zones):
            robot.last_message = 'worker_tray_mobile_zone_unavailable'
            return False
        try:
            return robot.place(item, f'worker_tray_mobile:{loc}')
        finally:
            node.ops.end(robot, robot.arm_safe, self.task.id, retain_zones_on_failure=True)

    def _manip(self, robot, s) -> bool:
        """ManipTask 1건: 도착 · 정지 확인 → 제어권(MANIPULATION) → ManipTask → 정지 확인 → 제어권 반환.
        TABLE_FULL 은 안전 대기 + 알림 + 재시도. 취소 · 비상정지는 가장 먼저 본다."""
        ops = getattr(self.node, 'ops', None)
        skill, item, loc = s.arg, s.target, s.loc
        for attempt in range(1 + TABLE_RETRY_MAX):
            if self.node.estop or self.task.cancel_event.is_set():
                return False
            if ops is not None and not ops.begin(robot, skill, loc, self.task.id):
                return False
            stopped = False
            try:
                code, items, stopped, msg = robot.manip(skill, item, loc, self._params(skill), self.task.id)
            finally:
                if ops is not None:
                    ops.end(robot, stopped, self.task.id)
            if code in ('OK', 'NO_ITEMS'):
                return True
            if code == 'TABLE_FULL':
                robot.state = RobotState.WAITING            # 안전 대기 (팔은 접힘 · 트레이 앞)
                self.log.warn(f'{loc} 트레이 가득 참(TABLE_FULL) → 안전 대기 후 재시도 {attempt + 1}/{TABLE_RETRY_MAX}',
                              robot_id=robot.id, task_id=self.task.id, category='task')
                if self._pause(float(getattr(self.node, 'table_retry_sec', TABLE_RETRY_SEC))):
                    return False
                continue
            robot.last_message = f'{code}: {msg}'
            self.log.warn(f'{skill} {item} 실패 {code} {msg}', robot_id=robot.id, task_id=self.task.id, category='task')
            return False
        return False

    def manip_call(self, robot, skill, item, loc):
        """ManipTask 1건 → (code, items). 제어권 begin/end 포함."""
        t = self.task
        if not self.node.ops.begin(robot, skill, loc, t.id):
            raise Aborted(f'{skill} 시작 불가 (제어권 · 정지 확인)')
        stopped = False
        try:
            code, items, stopped, msg = robot.manip(skill, item, loc, '', t.id)
        finally:
            self.node.ops.end(robot, stopped, t.id)
        return code, items

    def _params(self, skill) -> str:
        """탐색 범위는 zone 하나로 잠근 판매대 구역 (retail_shelf)."""
        return '{"zone": "shelf_search"}' if skill == 'shelf_search_pick' else ''

    def _toolbox_scan_pick(self, robot, item, approach):
        def abort():
            raise Aborted('TOOLBOX: 비상정지로 스캔 좌표 폐기')

        return scan_and_pick(self, robot, item, approach, abort)

    def _detect_pick(self, robot, item, *, workbench_toolbox=False, toolbox_batch=False) -> bool:
        """인식 → 집기. 실패하면 잠깐 기다렸다가 '다시 인식부터' (물체가 밀렸을 수 있으므로 이전 좌표 재사용 안 함).
        기다리는 동안에도 취소 · 비상정지를 바로 받는다."""
        base = float(getattr(self.node, 'pick_retry_sec', PICK_RETRY_SEC))
        why = ''
        for attempt in range(1 + MAX_PICK_RETRY):
            if self.node.estop or self.task.cancel_event.is_set():
                return False
            if attempt:
                delay = base * attempt
                self.log.warn(f'{item} {why} → {delay:.1f}s 뒤 재인식 · 재시도 {attempt}/{MAX_PICK_RETRY}',
                              robot_id=robot.id, task_id=self.task.id)
                robot.state = RobotState.DETECTING
                if self._pause(delay):
                    return False
            robot.state = RobotState.DETECTING
            if workbench_toolbox:
                robot.arm_safe = False
                pose = self.node.detector.detect(robot.id, item, workbench_toolbox=True)
                if pose is None:
                    if toolbox_batch:
                        robot.last_message = 'workbench_observation_unconfirmed'
                    return False
                robot.arm_safe = True
                self._check()
            elif (self.node.locs['items'].get(item, {}).get('supply_skill') == 'stock_pick'
                  and not self.node.capabilities.profile.startswith('fake')):
                from .scenarios.stock_supply import scan_and_pick

                def abort():
                    raise Aborted('STOCK: 비상정지로 스캔 좌표 폐기')

                return scan_and_pick(self, robot, item, abort)
            else:
                slot = self.task.toolbox_slots.get(item)
                if slot and self.node.capabilities.profile == 'isaac_slots':
                    pose = self.node.detector.detect(robot.id, f'{item}:{slot}')
                else:
                    pose = self.node.detector.detect(robot.id, item)
            if pose is None:
                why = '인식 실패'
                continue
            slot = self.task.toolbox_slots.get(item)
            if slot:
                picked = robot.pick(item, pose, toolbox_slot=slot)
            else:
                picked = robot.pick(item, pose, toolbox_batch=True) if toolbox_batch else robot.pick(item, pose)
            if picked:
                return True
            if toolbox_batch:
                return False
            if not robot.arm_safe:                       # 팔 · 물체 상태 불확실 → 다시 움직이지 않음
                return False
            why = '집기 실패'
        return False

    def _pause(self, sec) -> bool:
        """sec 동안 기다림 · 그 사이 취소 · 비상정지면 True."""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            if self.node.estop or self.task.cancel_event.wait(min(POLL, max(0.0, end - time.monotonic()))):
                return True
        return self.node.estop or self.task.cancel_event.is_set()


class SummonRunner:
    """특정 로봇을 특정 장소로 보내기 (작업과 무관). 예약 · 대기 규칙은 똑같이 따른다."""

    def __init__(self, node, robot, location):
        self.node = node
        self.robot = robot
        self.location = location

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        r = self.robot
        while True:
            wait_estop_clear(self.node)
            if self.node.mover.go(r, self.location):
                break
            if self.node.estop:
                continue
            r.state = RobotState.FAILED
            return
        r.state = RobotState.CHARGING if self.location == r.home else RobotState.WAITING
