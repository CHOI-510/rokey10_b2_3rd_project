"""최종 운영 시나리오 관제 로직 (경량): 작업장 세션 · 제어권 · 명령 · 대기열 · 정리.

- SessionManager : 작업장 세션 (대기 로봇 · 인계 원장 · 정비 완료 · 정리 상태). 기존 Task 와는 task_id 로만 연결.
- Ops            : 제어권(begin/end) + 명령(REQUEST · CLEANUP · WAIT · RETURN_HOME · SUMMON) + 대기열.
- CleanupRunner  : table_scan → cleanup_to 판정 → cleanup_pick → 이동 → drop → 재확인 (상한).
이동은 항상 node.mover.go() (reservations · rmf 공통). 새 IO 는 RobotHandle.manip 하나뿐이라 fake 로 시험한다.
"""
import os
import threading
import time

from repair_interfaces.msg import QueueEntry, RobotState, SessionState, TaskState

from repair_common import names
from repair_common.config_loader import ConfigLoader, bumper_route_zones
from repair_common.toolbox_slots import slot_specs

from .capabilities import supports_toolbox_cleanup
from .clients import wait_future
from .assist import KINDS, AssistRunner
from .scenario_fsm import Aborted, Cancelled, ScenarioRunner, wait_estop_clear
from .task_manager import Step

CLEANUP_ROUNDS = 3          # 정리 재확인 상한 (스캔 → 정리 → 재확인)
QUEUE_POLL = 1.0
SHELF_ZONE = 'shelf_search'


class SessionManager:
    def __init__(self, node):
        self.node = node
        self.sessions = {}                 # workplace → dict
        self._seq = 0
        self._lock = threading.RLock()

    def _open(self, workplace):
        s = self.sessions.get(workplace)
        if s is None or s['closed']:
            self._seq += 1
            s = {'id': f'S{self._seq:03d}-{workplace}', 'workplace': workplace, 'robots': [], 'ledger': [],
                 'done': False, 'state': 'IDLE', 'tasks': [], 'closed': False, 'alerts': set()}
            self.sessions[workplace] = s
        return s

    def _save(self, s):
        db = getattr(self.node, 'db', None)
        if db is not None:
            db.session_save(s['id'], s['workplace'], s['state'], s['robots'], s['done'], s['closed'])

    def get(self, workplace):
        with self._lock:
            s = self.sessions.get(workplace)
            return None if s is None or s['closed'] else s

    def join(self, workplace, robot, task_id=''):
        with self._lock:
            s = self._open(workplace)
            if robot.id not in s['robots']:
                s['robots'].append(robot.id)
            robot.session_id, s['state'] = s['id'], 'WAITING'
            if task_id and task_id not in s['tasks']:
                s['tasks'].append(task_id)
            self._save(s)
            return s

    def leave(self, robot):
        with self._lock:
            for s in self.sessions.values():
                if robot.id in s['robots']:
                    s['robots'].remove(robot.id)
                    if not s['robots'] and not s['ledger']:
                        s['closed'], s['state'] = True, 'IDLE'
                    self._save(s)
            robot.session_id = ''

    def handoff(self, workplace, task_id, items, robot_ids):
        """인계 원장: 공급한 품목을 트레이에 두었다는 기록 (정리 때 대조)."""
        with self._lock:
            s = self._open(workplace)
            for item, rid in zip(items, robot_ids):
                s['ledger'].append({'item': item, 'task': task_id, 'robot': rid, 'status': 'open'})
                db = getattr(self.node, 'db', None)
                if db is not None:
                    db.handoff(s['id'], task_id, 'handoff', item, rid)
            s['tasks'].append(task_id)
            self._save(s)

    def maintenance_done(self, workplace) -> bool:
        with self._lock:
            s = self.get(workplace)
            if s is None:
                return False
            s['done'], s['state'] = True, 'MAINTENANCE_DONE'
            self._save(s)
            return True

    def waiting(self, workplace):
        s = self.get(workplace)
        return [self.node.robots[r] for r in (s['robots'] if s else []) if r in self.node.robots]

    def mark_cleaned(self, workplace, item, task_id, robot_id, kind='cleanup'):
        with self._lock:
            s = self._open(workplace)
            for row in s['ledger']:
                if row['item'] == item and row['status'] == 'open':
                    row['status'] = 'cleaned'
                    break
            db = getattr(self.node, 'db', None)
            if db is not None:
                db.handoff(s['id'], task_id, kind, item, robot_id, 'done')

    def open_items(self, workplace):
        s = self.get(workplace)
        return [r['item'] for r in (s['ledger'] if s else []) if r['status'] == 'open']

    def to_msgs(self):
        out = []
        with self._lock:
            for s in self.sessions.values():
                if s['closed']:
                    continue
                out.append(SessionState(session_id=s['id'], workplace=s['workplace'], state=s['state'],
                                        robots=list(s['robots']), handoffs=[r['item'] for r in s['ledger'] if r['status'] == 'open'],
                                        maintenance_done=bool(s['done']), task_ids=list(s['tasks'][-5:])))
        return out


class Ops:
    """제어권 · 명령 · 대기열."""

    def __init__(self, node):
        self.node = node
        self.queue = {}                    # task_id → {'command', 'workplace', 'reason', 'since'}
        self._qlock = threading.Lock()
        self.slots = (slot_specs(ConfigLoader().load('toolbox_slots.yaml'))
                      if getattr(getattr(node, 'capabilities', None), 'profile', '') in ('fake_slots', 'isaac_slots')
                      else {})
        self.slot_owners = node.db.load_toolbox_reservations() if self.slots else {}

    def release_slot(self, task, item):
        slot = task.toolbox_slots.get(item)
        with self.node.lock:
            if slot:
                self.node.inventory.put(item, persist=lambda stock:
                                        self.node.db.release_toolbox_reservation(slot, stock))
                self.slot_owners.pop(slot)
            else:
                self.node.inventory.put(item)

    # ── 제어권 (실제 베이스 명령 상호 배제 + 실행부 ACK)
    def stop_confirmed(self, robot) -> bool:
        mover = self.node.mover
        probe = getattr(mover, '_still', None) if getattr(mover, 'external_traffic', False) else None
        if robot.control_override or robot.state == RobotState.ESTOP:      # 이미 팔 제어권 · 정지 상태
            return False
        return probe(robot.id) is not None if probe else True

    def begin(self, robot, skill, loc, task_id='', *, extra_zones=()) -> bool:
        """도착 → 정지 확인 → 구역 잠금 → MANIPULATION. 정지 미확인 · 격리 중이면 시작하지 않는다."""
        ev, res = self.node.events, self.node.reservations
        if robot.control_override == 'QUARANTINED':
            ev.error('격리 상태 · 팔 동작 거절', robot_id=robot.id, task_id=task_id, category='control')
            return False
        if not self.stop_confirmed(robot):
            ev.error('정지 미확인 · 팔 동작 시작 안 함', robot_id=robot.id, task_id=task_id, category='control')
            return False
        zones = (SHELF_ZONE,) if skill == 'shelf_search_pick' and SHELF_ZONE in res.zones else extra_zones
        if zones:
            if set(zones) - res.zones.keys():
                return False
            ok, why = res.lock_zones(zones, f'{robot.id}:manip', [r for r in self.node.robots.values() if r is not robot])
            if not ok:
                ev.warn(f'구역 잠금 실패: {why}', robot_id=robot.id, task_id=task_id, category='zone')
                return False
            ev.info(f'구역 잠금: {list(zones)}', robot_id=robot.id, task_id=task_id, category='zone')
            mover = self.node.mover
            if getattr(mover, 'external_traffic', False) and res.zone_lanes and not mover.wait_lanes_closed():
                res.unlock_zones(f'{robot.id}:manip')
                return False
        robot.control_override = 'MANIPULATION'
        ev.info(f'제어권 MANIPULATION · {skill} {loc}', robot_id=robot.id, task_id=task_id, category='control')
        return True

    def end(self, robot, stopped: bool, task_id='', *, retain_zones_on_failure=False):
        """안전 자세 · 정지 확인 후 NAVIGATION 반환 → (rmf) 위치 재동기화. 확인 못 하면 QUARANTINED."""
        ev, res = self.node.events, self.node.reservations
        if stopped or not retain_zones_on_failure:
            res.unlock_zones(f'{robot.id}:manip')
        if not stopped:
            robot.control_override = 'QUARANTINED'
            ev.error('팔 정지 미확인 → 격리 (작업자 확인 후 소환으로 해제)', robot_id=robot.id, task_id=task_id,
                     category='control')
            return
        robot.control_override = ''
        ev.info('제어권 NAVIGATION 반환', robot_id=robot.id, task_id=task_id, category='control')
        mover = self.node.mover
        if getattr(mover, 'external_traffic', False) and hasattr(mover, 'resync_external'):
            place = mover.resync_external(robot)
            if place:
                robot.location = place
            else:
                ev.error('위치 재동기화 실패 → RMF 이동 보류', robot_id=robot.id, task_id=task_id, category='control')

    def summon_block(self, robot) -> str:
        """소환으로 움직이면 안 되는 이유 · 없으면 ''. 보닛 등을 잡고 있으면 소환 대신 RELEASE(작업자 확인)가 먼저."""
        if getattr(robot, 'holding', ''):
            return (f'{robot.id} {robot.holding} 유지 중 · 실행부 안전 확인 후 운영 명령 RELEASE 로 격리 해제한 뒤 소환')
        return ''

    def _release_cmd(self, robot_ids):
        n = self.node
        if not robot_ids or any(r not in n.robots for r in robot_ids):
            return False, '', 'INVALID', f'해제할 로봇 지정 필요: {robot_ids}'
        with n.lock:
            if any(n.robots[rid].state == RobotState.WAIT_OPERATOR
                   or rid in getattr(getattr(n, 'operator_recoveries', None), 'pending', {}) for rid in robot_ids):
                return False, '', 'REJECTED', '작업자 확인 탭에서 해당 실패 단계를 처리하세요'
            done = []
            for rid in robot_ids:
                r = n.robots[rid]
                if r.control_override == 'QUARANTINED' or getattr(r, 'holding', ''):
                    self.release_quarantine(r)
                    r.holding = ''
                    self.node.reservations.unlock_zones(f'{r.id}:manip')
                    done.append(rid)
        return True, '', 'OK', f'격리 해제: {", ".join(done) or "대상 없음"}'

    def release_quarantine(self, robot):
        if robot.control_override == 'QUARANTINED':
            robot.control_override = ''
            holder = getattr(robot, 'hold_holder', '')
            if holder:                       # 보닛 유지 중 격리였다면 잠가 둔 구역도 함께 푼다
                self.node.reservations.unlock_zones(holder)
                robot.hold_holder = ''
                robot.holding = ''
            self.node.events.warn('작업자 확인 → 격리 해제', robot_id=robot.id, category='control')

    # ── 로봇 선택: 같은 작업장 대기 로봇 우선
    def pick(self, workplace, requirement, requested=None):
        n = self.node
        sess = [r for r in n.sessions.waiting(workplace) if n.allocator.matches(r, requirement) and r.available()]
        if requested:
            return n.allocator.pick(n.robots, 1, [requested], [requirement])
        if sess:
            got = n.allocator.pick(n.robots, 1, [sess[0].id], [requirement])
            if got:
                return got
        return n.allocator.pick(n.robots, 1, requirements=[requirement])

    # ── RMF 입찰 (L3-B): 작업유형 기준 · 로봇 1대 작업만
    def _bid(self, requirement, robot_ids) -> bool:
        mover = self.node.mover
        return bool(getattr(mover, 'bid', None)) and not any(robot_ids) and bool(mover.eligible(requirement))

    def _start_bid(self, task, start, loc=None):
        n = self.node
        threading.Thread(target=n.mover.run_bid, daemon=True, args=(
            n, task, start, lambda note: ScenarioRunner(n, task, [])._finish(TaskState.CANCELED, note), loc)).start()

    # ── 대기열
    def queue_msgs(self):
        with self._qlock:
            return [QueueEntry(task_id=k, command=v['command'], workplace=v['workplace'], reason=v['reason'],
                               since=v['since']) for k, v in self.queue.items()]

    def enqueue(self, task, command, requirement, start, count=1):
        """로봇이 날 때까지 기다렸다가 start(robots). 취소하면 재고를 되돌리고 CANCELED."""
        with self._qlock:
            self.queue[task.id] = {'command': command, 'workplace': task.workplace, 'since': time.time(),
                                   'reason': f'{requirement or "any"} 로봇 부족' + (' (동시 확보)' if count > 1 else '')}
        task.state, task.step = TaskState.ALLOCATING, '대기열 (로봇 부족)'
        self.node.events.info(f'{command} 대기열 등록: {task.id}', task_id=task.id, category='task')

        def loop():
            while not task.cancel_event.is_set():
                with self.node.lock:
                    if count == 1:
                        robots = self.pick(task.workplace, requirement)
                    else:                          # 2대 작업은 동시 확보 (부분 배정 금지)
                        robots = self.node.allocator.pick(
                            {k: r for k, r in self.node.robots.items() if r.arm_safe}, count, requirements=requirement)
                    if robots:
                        for r in robots:
                            r.task_id = task.id
                            task.robot_ids.append(r.id)
                        break
                time.sleep(QUEUE_POLL)
            else:
                robots = None
            with self._qlock:
                self.queue.pop(task.id, None)
            if robots is None:
                if task.task_type in ('SUPPLY', 'BUMPER_SUPPLY', 'ASSIST'):
                    with self.node.lock:
                        for i in task.items:
                            self.release_slot(task, i)
                ScenarioRunner(self.node, task, [])._finish(TaskState.CANCELED, '대기열에서 취소')
                return
            start(robots)
        threading.Thread(target=loop, daemon=True).start()

    # ── 명령
    def command(self, command, workplace='', items=(), robot_ids=(), params=''):
        """→ (accepted, task_id, code, message)."""
        n = self.node
        workplace = workplace or n.tasks.default_workplace
        command = command.upper()
        if command not in ('SUMMON', 'REQUEST', 'WAIT', 'CLEANUP', 'ASSIST', 'RETURN_HOME', 'RELEASE'):
            return False, '', 'INVALID', f'알 수 없는 명령: {command}'
        if command == 'RELEASE':                      # 작업자가 실행부 안전(보닛 닫힘 · 흡착 해제)을 확인한 뒤 격리 해제
            return self._release_cmd(list(robot_ids))
        if n.estop and command != 'RETURN_HOME':
            return False, '', 'ESTOP', '비상정지 중'
        if workplace not in n.locs['workplaces']:
            return False, '', 'INVALID', f'없는 작업장: {workplace}'
        if command == 'CLEANUP':
            if list(items) == [names.FRONT_BUMPER]:
                return self._coop(workplace, list(robot_ids), dispose=True)
            return self._cleanup(workplace, list(robot_ids))
        if command == 'WAIT':
            return self._wait(workplace, list(robot_ids))
        if command == 'RETURN_HOME':
            return self._return_home(workplace, list(robot_ids))
        if command == 'SUMMON':
            ok, msg = n.summon(robot_ids[0] if robot_ids else '', workplace if not items else items[0])
            return ok, '', 'OK' if ok else 'FAILED', msg
        if command == 'ASSIST':
            return self._assist(workplace, items[0] if items else '', list(robot_ids))
        if list(items) == [names.FRONT_BUMPER]:
            return self._coop(workplace, list(robot_ids), dispose=False)
        return self._request(workplace, list(items), list(robot_ids))

    def _request(self, workplace, items, robot_ids):
        n = self.node
        with n.lock:
            err = n._validate(items, workplace, allow_session=True)
            if err:
                code = 'UNSUPPORTED' if err.startswith('UNSUPPORTED') else 'REJECTED'
                n.events.warn(f'작업 거절: {err}', category='task')
                return False, '', code, err
            item = items[0]
            requirements = [n.locs['items'][name].get('requires') for name in items]
            req = requirements[0]
            if len(items) > 1:
                if not self.slots:
                    return False, '', 'REJECTED', '이 명령은 작업 요청 화면에서 여러 공구상자를 접수하세요'
                bid = False
                robots = n.allocator.pick(n.robots, len(items), robot_ids, requirements)
                if not robots:
                    return False, '', 'REJECTED', '공구상자 A/B 동시 공급에는 배정 가능한 로봇 2대가 필요합니다'
            else:
                bid = self._bid(req, robot_ids)
                robots = [] if bid else self.pick(workplace, req, robot_ids[0] if robot_ids else None)
            slots = {}
            if self.slots:
                rack_load = {spec['rack']: 0 for spec in self.slots.values()}
                for key in self.slot_owners:
                    rack_load[self.slots[key]['rack']] += 1
                for name in items:
                    if n.locs['items'][name].get('request_group') != 'toolboxes':
                        continue
                    if (workplace, name) in self.slot_owners.values():
                        return False, '', 'REJECTED', '같은 작업장에 같은 품목의 공구상자가 이미 배정됨'
                    candidates = [key for key, spec in self.slots.items()
                                  if spec['item'] == name and key not in self.slot_owners]
                    slot = min(candidates, key=lambda key: rack_load[self.slots[key]['rack']], default=None)
                    if slot is None:
                        return False, '', 'REJECTED', '가용 공구상자 슬롯 없음'
                    slots[name] = slot
                    rack_load[self.slots[slot]['rack']] += 1
            task = n.tasks.create(items, workplace, robots or [])
            task.task_type, task.bid_requires = 'SUPPLY', req or ''
            task.toolbox_slots.update(slots)
            try:
                n.inventory.take_all(items, persist=lambda c: n.db.task_created(task, task.seq, stock=c))
            except Exception:
                n.tasks.discard(task.id)
                raise
            for name, slot in slots.items():
                self.slot_owners[slot] = (workplace, name)
            n.db.task_meta(task.id, 'SUPPLY', '', None)
            n.notify_low_stock(items)
            if bid:
                task.state, task.step = TaskState.ALLOCATING, 'RMF 입찰 중'
                self._start_bid(task, lambda rs: ScenarioRunner(n, task, rs).start())
                msg = f'{task.id} 접수 · {item} → RMF 입찰'
            elif robots:
                for robot in robots:
                    robot.task_id = task.id
                ScenarioRunner(n, task, robots).start()
                msg = f'{task.id} 접수 · ' + ', '.join(f'{name}→{robot.id}' for name, robot in zip(items, robots))
            else:
                self.enqueue(task, 'REQUEST', req, lambda rs: ScenarioRunner(n, task, rs).start())
                msg = f'{task.id} 대기열 · 로봇 부족'
        n.events.info(msg, task_id=task.id, category='task')
        return True, task.id, 'OK', msg

    def _cleanup(self, workplace, robot_ids):
        n = self.node
        if self.slots or supports_toolbox_cleanup(n):
            with n.lock:
                items = n.sessions.open_items(workplace)
                if items and all(item in ('toolbox_A', 'toolbox_B') for item in items):
                    return self._cleanup_toolboxes(workplace, robot_ids)
        why = n.capabilities.check_feature('cleanup')
        if why:
            n.events.warn(f'정리 거절: {why}', category='task')
            return False, '', 'UNSUPPORTED', why
        for skill in ('table_scan', 'cleanup_pick', 'drop'):
            if not n.capabilities.skill_ok(skill):
                return False, '', 'UNSUPPORTED', f'UNSUPPORTED: {skill} 실행부 미준비'
        with n.lock:
            if n.tasks.active_in(workplace):
                return False, '', 'REJECTED', f'{workplace} 에 진행 중 작업 · 끝난 뒤 정리'
            bid = self._bid('gripper', robot_ids)
            robots = [] if bid else self.pick(workplace, 'gripper', robot_ids[0] if robot_ids else None)   # 정리는 gripper 만 (suction 배정 금지)
            task = n.tasks.create([], workplace, robots or [])
            task.task_type, task.bid_requires = 'CLEANUP', 'gripper'
            n.db.task_created(task, task.seq)
            n.db.task_meta(task.id, 'CLEANUP', '', None)
            if bid:
                task.state, task.step = TaskState.ALLOCATING, 'RMF 입찰 중'
                self._start_bid(task, lambda rs: CleanupRunner(n, task, rs).start(), n.tasks.tray(task))
                msg = f'{task.id} 정리 접수 · RMF 입찰'
            elif robots:
                robots[0].task_id = task.id
                CleanupRunner(n, task, robots).start()
                msg = f'{task.id} 정리 접수 · {robots[0].id}'
            else:
                self.enqueue(task, 'CLEANUP', 'gripper', lambda rs: CleanupRunner(n, task, rs).start())
                msg = f'{task.id} 정리 대기열 · gripper 로봇 부족'
        n.events.info(msg, task_id=task.id, category='task')
        return True, task.id, 'OK', msg

    def _cleanup_toolboxes(self, workplace, robot_ids):
        """Recover known handoffs using the production PickPlace return sequence."""
        n = self.node
        with n.lock:
            if n.tasks.active_in(workplace):
                return False, '', 'REJECTED', f'{workplace} 에 진행 중 작업'
            items = n.sessions.open_items(workplace)
            if not items or any(item not in ('toolbox_A', 'toolbox_B') for item in items):
                return False, '', 'UNSUPPORTED', '등록된 공구상자 인계가 필요합니다'
            robots = self.pick(workplace, 'gripper', robot_ids[0] if robot_ids else None)
            if not robots:
                return False, '', 'REJECTED', '가용 투핑거 로봇 없음'
            task = n.tasks.create(items, workplace, robots)
            task.task_type = 'CLEANUP'
            task.toolbox_slots.update({item: key for key, (wp, item) in self.slot_owners.items()
                                       if wp == workplace and item in items})
            robots[0].task_id = task.id
            n.db.task_created(task, task.seq)
            n.db.task_meta(task.id, 'CLEANUP', '', None)
        ToolboxCleanupRunner(n, task, robots).start()
        return True, task.id, 'OK', f'{task.id} 공구상자 회수 접수'

    # ── 협동: 범퍼 운반(BUMPER_SUPPLY) · 폐기(BUMPER_DISPOSE = bumper_rack_N → waste) · CooperativeTransport 재사용
    def bumper_request(self, workplace, robot_ids):
        """/work/request(CLI)의 front_bumper → _coop 과 같은 길. 두 대가 지금 없으면 대기열 대신 거절(기존 계약)."""
        n = self.node
        if n.estop:
            return False, '', 'ESTOP', '비상정지 중 · 협동 작업 요청 불가'
        if workplace not in n.locs['workplaces']:
            return False, '', 'INVALID', f'없는 작업장: {workplace}'
        off = [r for r in robot_ids if r and r not in n.robots]
        if off:
            return False, '', 'REJECTED', f'가동 중이 아닌 로봇 지정: {off}'
        if len(robot_ids) > 2:
            return False, '', 'REJECTED', '협동 작업은 Leader와 Follower 두 대만 지정 가능'
        for rid in robot_ids:
            if rid and not n.allocator.matches(n.robots[rid], 'gripper'):
                return False, '', 'REJECTED', f'{rid} 배정 불가: {names.FRONT_BUMPER}에 gripper 필요'
        with n.lock:
            ready = {k: r for k, r in n.robots.items() if r.arm_safe}
            if n.allocator.pick(ready, 2, robot_ids, ['gripper', 'gripper']) is None:
                return False, '', 'REJECTED', '협동 작업에 배정 가능한 로봇 두 대 필요'
            return self._coop(workplace, robot_ids, dispose=False)

    def _coop(self, workplace, robot_ids, dispose):
        n = self.node
        kind = 'BUMPER_DISPOSE' if dispose else 'BUMPER_SUPPLY'
        why = n.capabilities.check_feature('bumper_dispose' if dispose else 'cooperative_transport')
        if why:
            n.events.warn(f'{kind} 거절: {why}', category='task')
            return False, '', 'UNSUPPORTED', why
        client = getattr(n, 'cooperative_client', None)
        if client is None or not client.server_is_ready():
            return False, '', 'REJECTED', '협동 실행기 사용 불가'
        rmf = getattr(n.mover, 'cooperative', None)
        if getattr(n.mover, 'external_traffic', False) and (not rmf or kind not in rmf.get('allow', ['BUMPER_SUPPLY'])):
            return False, '', 'UNSUPPORTED', f'RMF 협동 허용 작업 아님: {kind}'
        item = names.FRONT_BUMPER
        wp = n.locs['workplaces'][workplace]
        with n.lock:
            if n.tasks.active_in(workplace):
                return False, '', 'REJECTED', f'{workplace} 에 진행 중 작업 · 끝난 뒤 요청'
            if not dispose and n.inventory.lacking([item]):
                return False, '', 'REJECTED', f'재고 부족: {item}'
            pickup = wp['bumper_rack'] if dispose else bumper_pickup(n.locs['items'][item])
            receiving = 'waste' if dispose else n.tasks.tray(type('T', (), {'workplace': workplace})())
            if not dispose:
                try:
                    bumper_route_zones(n.policy, n.locs, pickup, receiving, workplace=workplace)
                except ValueError as exc:
                    return False, '', 'UNSUPPORTED', str(exc)
            if getattr(n, 'real_mode', False) and {pickup, receiving} & set(getattr(n, 'provisional', ())):
                return False, '', 'REJECTED', '임시(provisional) 좌표는 real_mode 에서 이동 불가'
            if (not dispose and (n.locs.get('scenario') or {}).get('require_vehicle')
                    and not n.equipment.bay_vehicle(workplace)):
                return False, '', 'REJECTED', f'{workplace} 에 차량 없음 · 먼저 입고'
            from .cooperative_transport import CooperativeRunner

            cand = {k: r for k, r in n.robots.items() if r.arm_safe}
            pair = n.allocator.pick(cand, 2, robot_ids, ['gripper', 'gripper'])
            task = n.tasks.create([item], workplace, pair or [])
            task.task_type = kind
            if not dispose:
                n.inventory.take_all([item], persist=lambda c: n.db.task_created(task, task.seq, stock=c))
            else:
                n.db.task_created(task, task.seq)
            n.db.task_meta(task.id, kind, '', None)

            def start(robots):
                for r, role in zip(robots, ('leader', 'follower')):
                    r.role, r.state = role, RobotState.MOVING
                    n.db.robot_role(task.id, r.id, role)
                CooperativeRunner(n, task, robots, pickup, receiving, kind, reserve=True).start()
            if pair:
                for r in pair:
                    r.task_id = task.id
                start(pair)
                msg = f'{task.id} {kind} 접수 · Leader={pair[0].id} Follower={pair[1].id}'
            else:
                self.enqueue(task, kind, ['gripper', 'gripper'], start, count=2)
                msg = f'{task.id} {kind} 대기열 · gripper 2대 동시 확보 필요'
        n.events.info(msg, task_id=task.id, category='task')
        return True, task.id, 'OK', msg

    # ── ASSIST: gripper + suction 동시 확보
    def _assist(self, workplace, kind, robot_ids):
        n = self.node
        why = n.capabilities.check_feature('assist')
        for skill in ('shelf_search_pick', 'bonnet_open', 'bonnet_close', 'pour'):
            why = why or (None if n.capabilities.skill_ok(skill) else f'UNSUPPORTED: {skill} 실행부 미준비')
        if why:
            n.events.warn(f'ASSIST 거절: {why}', category='task')
            return False, '', 'UNSUPPORTED', why
        item = KINDS.get(kind)
        if item is None:
            return False, '', 'INVALID', f'ASSIST 종류: {", ".join(KINDS)}'
        with n.lock:
            err = n._validate([item], workplace, allow_session=True)
            if err:
                return False, '', 'UNSUPPORTED' if err.startswith('UNSUPPORTED') else 'REJECTED', err
            pair = n.allocator.pick({k: r for k, r in n.robots.items() if r.arm_safe}, 2, robot_ids,
                                    ['gripper', 'suction'])
            task = n.tasks.create([item], workplace, pair or [])
            task.task_type = 'ASSIST'
            n.inventory.take_all([item], persist=lambda c: n.db.task_created(task, task.seq, stock=c))
            n.db.task_meta(task.id, 'ASSIST', '', None)
            n.notify_low_stock([item])

            def start(robots):
                for r, role in zip(robots, ('assist_gripper', 'assist_suction')):
                    r.role = role
                    n.db.robot_role(task.id, r.id, role)
                AssistRunner(n, task, robots).start()
            if pair:
                for r in pair:
                    r.task_id = task.id
                start(pair)
                msg = f'{task.id} ASSIST {kind} · gripper={pair[0].id} suction={pair[1].id}'
            else:
                self.enqueue(task, 'ASSIST', ['gripper', 'suction'], start, count=2)
                msg = f'{task.id} ASSIST 대기열 · gripper+suction 동시 확보 필요'
        n.events.info(msg, task_id=task.id, category='task')
        return True, task.id, 'OK', msg

    def _wait(self, workplace, robot_ids):
        n = self.node
        with n.lock:
            robots = self.pick(workplace, 'gripper', robot_ids[0] if robot_ids else None)
            if not robots:
                return False, '', 'REJECTED', '대기 가능한 로봇 없음'
            r = robots[0]
            park = next((p for p in n.tasks.locs['workplaces'][workplace].get('park', [])
                         if n.reservations.snapshot().get(p) in (None, r.id)), None)
            if park is None:
                return False, '', 'REJECTED', f'{workplace} 대기 칸 없음'
            r.state = RobotState.MOVING

        def run():
            wait_estop_clear(n)
            if n.mover.go(r, park):
                r.state = RobotState.WAITING
                n.sessions.join(workplace, r)
            else:
                r.state = RobotState.FAILED
        threading.Thread(target=run, daemon=True).start()
        return True, '', 'OK', f'{r.id} → {workplace} 대기'

    def _in_use(self, r) -> str:
        """다른 흐름이 이 로봇을 움직이고 있는 이유 · 없으면 ''. WAITING 은 '작업 중 대기' 일 수도 있다."""
        task = self.node.tasks.get(r.task_id) if r.task_id else None
        if r.task_id and (task is None or not task.finished()):
            return f'{r.task_id} 작업 중'
        if r.control_override:
            return f'제어권 {r.control_override}'
        return '구역 대피 중' if r.yield_req else ''

    def _return_home(self, workplace, robot_ids):
        n = self.node
        with n.lock:
            asked = [n.robots[r] for r in robot_ids if r in n.robots] or n.sessions.waiting(workplace)
            busy = [(r, self._in_use(r)) for r in asked]
            why = ', '.join(f'{r.id}({w})' for r, w in busy if w)
            targets = [r for r, w in busy if not w and (r.available() or r.state == RobotState.WAITING)]
            if not targets:
                msg = f'복귀 불가: {why} · 작업을 끝내거나 취소한 뒤 다시 요청' if why else '복귀시킬 대기 로봇 없음'
                return False, '', 'REJECTED', msg
            for r in targets:
                r.state = RobotState.MOVING

        def one(r):
            wait_estop_clear(n)
            n.sessions.leave(r)
            if n.mover.go(r, r.home):
                r.state = RobotState.CHARGING
            else:
                r.state = RobotState.FAILED
        for r in targets:
            threading.Thread(target=one, args=(r,), daemon=True).start()
        return True, '', 'OK', f'{", ".join(r.id for r in targets)} 복귀' + (f' · 제외: {why}' if why else '')


class CleanupRunner(ScenarioRunner):
    """정리: 트레이 스캔(YOLO) → 품목별 cleanup_to 판정 → 집기 → 이동 → 놓기 → 재확인 (상한)."""

    def start(self):
        self.task.state = TaskState.WORKING
        threading.Thread(target=self._run_safe, daemon=True).start()

    def _shuffle_workbench(self):
        if (os.environ.get(names.WORKBENCH_SHUFFLE_ENV, '1') != '1'
                or getattr(getattr(self.node, 'capabilities', None), 'profile', '') in ('fake', 'fake_slots')):
            return
        from std_srvs.srv import Trigger

        n, t = self.node, self.task
        service = f'{names.WORKBENCH_SHUFFLE_SERVICE}/{t.workplace}'
        client = n.create_client(Trigger, service, callback_group=n.cb)
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                raise Aborted('작업대 재배치 서비스 연결 실패')
            wait_estop_clear(n)
            self._check()
            t.step = '작업대 물품 재배치'
            future = client.call_async(Trigger.Request())
            result = wait_future(future, 5.0)
            if result is None:
                raise Aborted('작업대 재배치 응답 시간 초과')
            if not result.success:
                raise Aborted(f'작업대 재배치 실패 ({result.message})')
            self._check()
        finally:
            n.destroy_client(client)

    def _run(self):
        n, t = self.node, self.task
        robot = self.robots[0]
        tray = n.tasks.tray(t)
        sessions = n.sessions
        leftover = None
        robot.guard = t.cancel_event.is_set
        try:
            self._shuffle_workbench()
            self._exec(robot, Step('move', tray))
            expected = list(sessions.open_items(t.workplace))
            for rnd in range(CLEANUP_ROUNDS + 1):
                code, found = self._scan(robot, tray)
                if code == 'FAIL':
                    return self._finish(TaskState.FAILED, '인식 실패 · 정리 확인 필요')     # NO_ITEMS 와 구분
                if not found:
                    if rnd == 0 and expected:
                        n.events.warn(f'인계 원장 불일치: 원장 {expected} · 트레이 비어 있음', task_id=t.id,
                                      category='task')
                    leftover = []
                    break
                if rnd == 0 and set(found) != set(expected):
                    n.events.warn(f'인계 원장 불일치: 원장 {sorted(expected)} · 인식 {sorted(found)}', task_id=t.id,
                                  category='task')
                if rnd == CLEANUP_ROUNDS:
                    leftover = found
                    break
                for item in found:
                    self._clean_one(robot, item, tray)
            if leftover:
                return self._finish(TaskState.FAILED, f'정리 상한 초과 · 남은 품목 {leftover}')
            self._go_home(robot, '정리 완료')
            sessions.leave(robot)
            self._finish(TaskState.SUCCESS, '정리 완료 (NO_ITEMS 확인)')
        except Cancelled:
            robot.guard = None
            if robot.arm_safe and not robot.holding:
                self._go_home(robot, '취소')
            else:
                self._quarantine_arm(robot)
            self._finish(TaskState.CANCELED, '취소됨 (트레이 확인 필요)')
        except Aborted as e:
            self.log.error(str(e), robot_id=robot.id, task_id=t.id, category='task')
            self._finish(TaskState.FAILED, str(e))
        finally:
            robot.guard = None
            robot.task_id = ''

    def _cleanup_manip(self, robot, skill, item, location):
        while True:
            self._check()
            t0 = time.time()
            generation = getattr(self.node, 'estop_generation', 0)
            robot.recovery_terminal = False
            code, items = self.manip_call(robot, skill, item, location)
            if code in ('OK', 'NO_ITEMS') and (code == 'OK' or skill == 'table_scan'):
                return code, items
            stage = f'{skill} {item} @ {location}'
            robot.last_message = f'{code}: {robot.last_message}'
            if self.db:
                self.db.step(self.task.id, robot.id, stage, False, t0, time.time())
            recoveries = getattr(self.node, 'operator_recoveries', None)
            if recoveries is None or generation != getattr(self.node, 'estop_generation', 0):
                return code, items
            choice = recoveries.wait(self.task, robot, skill, item, stage)
            if choice == 'complete':
                robot.holding = item if skill == 'cleanup_pick' else ''
                return 'OK', []
            if choice == 'cancel':
                raise Cancelled()
            if choice != 'retry':
                return code, items

    def _scan(self, robot, tray):
        self._check()
        code, items = self._cleanup_manip(robot, 'table_scan', '', tray)
        if code == 'NO_ITEMS':
            return 'OK', []
        if code != 'OK':
            return 'FAIL', []
        return 'OK', [i for i in items if i in self.node.locs['items']]

    def _clean_one(self, robot, item, tray):
        n, t = self.node, self.task
        spec = n.locs['items'][item]
        with n.lock:
            slot = next((key for key, owner in n.ops.slot_owners.items()
                         if owner == (t.workplace, item)), None)
        if slot and item in n.sessions.open_items(t.workplace):
            t.toolbox_slots[item] = slot
            steps = n.tasks.plan_return(t, item, robot, workbench_toolbox=True)
            for step in steps[:-2]:
                self._exec(robot, step)
            with n.lock:
                n.ops.release_slot(t, item)
                n.sessions.mark_cleaned(t.workplace, item, t.id, robot.id)
            self._exec(robot, Step('move', tray))
            return
        dest = spec.get('cleanup_to')
        if not dest or spec.get('cleanup_requires') not in (None, robot.hardware):
            n.events.warn(f'{item}: 정리 대상 아님 (cleanup_to 없음 · 장착 불일치)', robot_id=robot.id, task_id=t.id,
                          category='task')
            return
        code, _ = self._cleanup_manip(robot, 'cleanup_pick', item, tray)
        if code != 'OK':
            raise Aborted(f'{item} 집기 실패 ({code})')
        self._exec(robot, Step('move', dest))
        code, _ = self._cleanup_manip(robot, 'drop', item, dest)
        if code != 'OK':
            raise Aborted(f'{item} 놓기 실패 ({code})')
        if robot.holding == item:
            robot.holding = ''
        if dest != 'waste':
            n.inventory.put(item)                       # waste 품목은 재고에 더하지 않는다
        n.sessions.mark_cleaned(t.workplace, item, t.id, robot.id)
        self._exec(robot, Step('move', tray))


class ToolboxCleanupRunner(CleanupRunner):
    def _do(self, robot, step):
        if step.kind not in ('toolbox_batch_pick', 'toolbox_batch_return'):
            return super()._do(robot, step)
        n = self.node
        location = (n.tasks.tray(self.task) if step.kind == 'toolbox_batch_pick'
                    else n.locs['items'][step.target]['return_to'])
        if robot.location != location or n.reservations.snapshot().get(location) != robot.id:
            robot.last_message = 'toolbox_batch_reservation_missing'
            return False
        if not n.ops.begin(robot, step.kind, location, self.task.id):
            robot.last_message = 'toolbox_batch_control_unavailable'
            return False
        try:
            if step.kind == 'toolbox_batch_pick':
                return self._detect_pick(robot, step.target, workbench_toolbox=True, toolbox_batch=True)
            return robot.place(step.target, 'toolbox_batch_return')
        finally:
            n.ops.end(robot, robot.arm_safe, self.task.id)

    def _return_batch(self, robot):
        n, task = self.node, self.task
        self._exec(robot, Step('move', n.tasks.tray(task)))
        remaining = []
        for item in task.items:
            self._exec(robot, Step('toolbox_batch_pick', item))
            remaining.append(item)
            robot.holding = ','.join(remaining)
        self._exec(robot, Step('move', n.locs['items'][task.items[0]]['return_to']))
        for item in task.items:
            self._exec(robot, Step('toolbox_batch_return', item))
            remaining.remove(item)
            robot.holding = ','.join(remaining)
            n.inventory.put(item)
            n.sessions.mark_cleaned(task.workplace, item, task.id, robot.id)

    def _run(self):
        n, task, robot = self.node, self.task, self.robots[0]
        robot.guard = task.cancel_event.is_set
        try:
            self._shuffle_workbench()
            batch = (getattr(n, 'toolbox_batch_cleanup', False)
                     and not task.toolbox_slots
                     and len(task.items) == 2 and set(task.items) == {'toolbox_A', 'toolbox_B'}
                     and n.locs['items']['toolbox_A']['return_to'] == n.locs['items']['toolbox_B']['return_to']
                     and all(n.locs['items'][item]['return_preset'] == 'rack' for item in task.items))
            if batch:
                self._return_batch(robot)
            else:
                for item in task.items:
                    # One tracked load per trip. Confirm placement before posting a return.
                    steps = n.tasks.plan_return(task, item, robot, workbench_toolbox=True)
                    for step in steps[:-2]:
                        self._exec(robot, step)
                    with n.lock:
                        n.ops.release_slot(task, item)
                        n.sessions.mark_cleaned(task.workplace, item, task.id, robot.id)
            self._exec(robot, Step('home', robot.home))
            n.sessions.leave(robot)
            self._finish(TaskState.SUCCESS, '등록된 공구상자 반환 완료')
        except Cancelled:
            if robot.holding or not robot.arm_safe:
                self._quarantine_arm(robot)
            self._finish(TaskState.CANCELED, '취소됨 · 적재 및 정지 확인 필요')
        except Aborted as exc:
            self._finish(TaskState.FAILED, str(exc))
        finally:
            robot.guard = None
            robot.task_id = ''


def bumper_pickup(item_cfg) -> str:
    """범퍼 공급 출발지: 전용 보관대(supply_from) 우선 · 없으면 pick_from (부품 창고 stock 과 구분)."""
    return item_cfg.get('supply_from') or item_cfg['pick_from']
