"""동선 자동 대피 (차량 입출고 · 범퍼 협동 운반).

경로 구역을 잠그기 전에 구역 안 · 진입 예정 로봇(대기 칸 포함)을 refuge 로 옮긴다:
  check()   : 대피 가능한지 (파지 · 협동 · 보닛 유지 · 격리 중 로봇은 강제 이동 금지 → 불가 이유 = 로봇 이름)
  clear()   : yield 요청(작업 스레드는 단계 경계에서 일시정지, YIELDING) → 정지 확인 → refuge 이동 · 정지 확인
              차량 예상 경로 밖에서 이동 중이던 로봇은 옮기지 않고 제자리에 세운 뒤 정지만 확인한다
  restore() : 구역 해제 뒤 원래 자리로 복귀 → yield 해제 (작업은 같은 단계부터 재개)
정지 미확인이면 해제하지 않는다 (restore 는 그 로봇을 건드리지 않고 알림).
"""
import math
import threading
import time

from repair_interfaces.msg import RobotState

from repair_common.config_loader import location_xyyaw

EVAC_STATIONARY_SEC = 30.0       # 진행 중인 단계가 끝나 정지할 때까지 기다리는 한도
HOLD_STILL_SEC = 2.0             # 제자리 정지 판정: 이 시간 동안 위치가 변하지 않아야 한다 (wall)
HOLD_TIMEOUT_SEC = 30.0          # 제자리 정지를 기다리는 한도
HOLD_TOLERANCE_M = 0.02
HOLD_TOLERANCE_RAD = 0.03
POLL = 0.1


class Evacuation:
    def __init__(self, node):
        self.node = node
        self.moved = {}                  # holder → [(robot, origin, 이전 상태)]
        self._lock = threading.Lock()
        self.hold_still_sec = HOLD_STILL_SEC
        self.hold_timeout_sec = HOLD_TIMEOUT_SEC

    def enabled(self) -> bool:
        caps = getattr(self.node, 'capabilities', None)
        return bool(caps and caps.feature_ok('evacuation'))

    def refuges(self):
        return sorted(n for n in self.node.locs['locations'] if n.startswith('refuge'))

    def targets(self, zones, exclude=()):
        return self.node.reservations.robots_in(zones, list(self.node.robots.values()), exclude)

    @staticmethod
    def movable(r):
        """안전하게 옮길 수 있는가 → (ok, 이유)."""
        if r.control_override:
            return False, f'제어권 {r.control_override}'
        holding = getattr(r, 'holding', '')
        if holding in ('front_bumper', 'bonnet'):
            return False, f'{holding} 파지 · 유지 중'
        if r.state in (RobotState.PICKING, RobotState.PLACING, RobotState.DETECTING):
            return False, '팔 동작 중'
        if r.state in (RobotState.ESTOP, RobotState.FAILED, RobotState.OFFLINE, RobotState.WAIT_OPERATOR):
            return False, '정지 · 고장 상태'
        if not r.arm_safe:
            return False, '팔 상태 확인 필요'
        return True, ''

    def check(self, zones, exclude=()):
        """→ (ok, 이유). 이유 = '로봇이름(이유), …' · 대피 대상이 없어도 ok."""
        bad = [f'{r.id}({self.movable(r)[1]})' for r, _ in self.targets(zones, exclude) if not self.movable(r)[0]]
        return (not bad), ', '.join(bad)

    def _refuge_for(self, r, zones, *, sweep=None, interlock=None):
        res = self.node.reservations
        here = (r.x, r.y) if hasattr(r, 'x') else location_xyyaw(self.node.locs, r.location)[:2]
        free = []
        for n in self.refuges():
            if res.owner.get(n) not in (None, r.id) or self._in_zones(n, zones):
                continue
            if sweep and interlock is not None:
                rx, ry, ryaw = location_xyyaw(self.node.locs, n)
                if interlock.pose_in_regions(rx, ry, ryaw, sweep):
                    continue
            free.append(n)
        free.sort(key=lambda n: math.dist(here, location_xyyaw(self.node.locs, n)[:2]))
        return free[0] if free else None

    def _in_zones(self, place, zones):
        """장소가 잠글 구역에 드는가 (이름 목록 또는 좌표). 좌표만 겹쳐도 그리로 대피시키면 바로 잠금이 거절된다."""
        res = self.node.reservations
        x, y = location_xyyaw(self.node.locs, place)[:2]
        for z in zones:
            c = res.zones.get(z, {})
            if place in (c.get('places') or []):
                return True
            rect = c.get('rect')
            if rect and len(rect) == 4:
                x0, y0, x1, y1 = rect
                if min(x0, x1) <= x <= max(x0, x1) and min(y0, y1) <= y <= max(y0, y1):
                    return True
        return False

    @staticmethod
    def _outside_path(r, sweep, interlock) -> bool:
        """The robot's footprint is clear of the vehicle's swept path (unknown geometry counts as inside)."""
        if not sweep or interlock is None or not hasattr(r, 'x'):
            return False
        return not interlock.pose_in_regions(r.x, r.y, r.yaw, sweep)

    def _hold_still(self, r) -> bool:
        """Wait until the robot's localized pose stops changing, with a pose sample from that window."""
        ref, since = (r.x, r.y, r.yaw), time.monotonic()
        end = since + self.hold_timeout_sec
        while time.monotonic() < end and not self.node.estop:
            time.sleep(POLL)
            now, cur = time.monotonic(), (r.x, r.y, r.yaw)
            turn = abs(math.atan2(math.sin(cur[2] - ref[2]), math.cos(cur[2] - ref[2])))
            if math.dist(ref[:2], cur[:2]) > HOLD_TOLERANCE_M or turn > HOLD_TOLERANCE_RAD:
                ref, since = cur, now
            elif now - since >= self.hold_still_sec:
                sample = getattr(r, 'map_pose_sample', False)        # absent on backends without a pose stream
                if sample is False or (sample is not None and sample[0] >= since):
                    return True
        return False

    def describe(self) -> list:
        with self._lock:
            return [f'{r.id}: {origin} → {r.location} ({holder})'
                    for holder, items in self.moved.items() for r, origin, _ in items]

    def clear(self, zones, holder, on_phase=None, exclude=(), stationary_sec=EVAC_STATIONARY_SEC,
              *, extra_robots=(), sweep=None, interlock=None):
        """구역 안 로봇을 refuge 로 → (ok, 이유). 일부만 옮긴 채 실패하면 호출자가 restore(holder) 한다."""
        n = self.node
        res = n.reservations
        by_id = {r.id: r for r, _ in self.targets(zones, exclude)}
        in_zones = set(by_id)            # inside a route zone or heading to one of its places: always relocated
        for r in extra_robots:
            if r.id not in exclude:
                by_id.setdefault(r.id, r)
        targets = [(r, '') for r in by_id.values()]
        if not targets:
            return True, ''
        bad = [f'{r.id}({self.movable(r)[1]})' for r, _ in targets if not self.movable(r)[0]]
        if bad:
            why = ', '.join(bad)
            n.events.warn(f'대피 불가 → 이동 보류: {why}', category='evacuation')
            return False, f'대피 불가: {why}'
        robots = [r for r, _ in targets]
        for r in robots:
            r.yield_req = True
            if r.state == RobotState.MOVING and hasattr(r, 'cancel'):
                r.cancel()
        end = time.monotonic() + stationary_sec
        local_moves = getattr(res, 'local_moves', ())
        while (any(getattr(r, 'in_step', False) for r in robots)
               or any(r.id in local_moves for r in robots)) and time.monotonic() < end and not n.estop:
            time.sleep(POLL)
        busy = [r.id for r in robots if getattr(r, 'in_step', False) or r.id in local_moves]
        if busy or n.estop:
            for r in robots:
                r.yield_req = False
            return False, f'대피 불가: {", ".join(busy) or "비상정지"} 작업 단계가 끝나지 않음'
        results = {}

        def one(r):
            ok_, _ = self.movable(r)                       # 대기 중에 상태가 바뀌었을 수 있다
            if ok_ and r.id not in in_zones and self._outside_path(r, sweep, interlock):
                # Moving, but clear of the vehicle's path: stop where it is instead of driving to a refuge.
                origin, before = r.location, r.state
                with self._lock:
                    self.moved.setdefault(holder, []).append((r, origin, before))
                r.state = RobotState.YIELDING
                n.events.info('동선 대피 · 차량 경로 밖 → 제자리 정지', robot_id=r.id, category='evacuation')
                still = self._hold_still(r) and n.ops.stop_confirmed(r)
                if still and hasattr(res, 'finish_move'):
                    res.finish_move(r.id, True)            # the canceled move has ended in a confirmed stop
                r.state = RobotState.YIELDING
                results[r.id] = bool(still)
                return
            refuge = self._refuge_for(r, zones, sweep=sweep, interlock=interlock) if ok_ else None
            if refuge is None:
                results[r.id] = False
                return
            origin, before = r.location, r.state
            with self._lock:
                self.moved.setdefault(holder, []).append((r, origin, before))
            r.state = RobotState.YIELDING
            n.events.info(f'동선 대피 {origin} → {refuge}', robot_id=r.id, category='evacuation')
            moved = n.mover.go(r, refuge)
            if not moved and getattr(r, 'last_message', '') == 'not_sent':
                retry_end = time.monotonic() + 5.0
                while not moved and getattr(r, 'last_message', '') == 'not_sent' and time.monotonic() < retry_end and not n.estop:
                    time.sleep(0.25)
                    moved = n.mover.go(r, refuge)
            stopped = moved and n.ops.stop_confirmed(r)
            r.state = RobotState.YIELDING
            results[r.id] = bool(stopped)
        threads = [threading.Thread(target=one, args=(r,), daemon=True) for r in robots]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        failed = [r.id for r in robots if not results.get(r.id)]
        if failed:
            n.events.error(f'대피 실패 · 정지 미확인: {", ".join(failed)} · 이동 보류', category='evacuation')
            return False, f'대피 실패: {", ".join(failed)}'
        return True, ''

    def restore(self, holder):
        """구역을 푼 뒤 원래 자리로 복귀시키고 작업을 재개시킨다 (동기 · 정지 확인 뒤 yield 해제)."""
        n = self.node
        with self._lock:
            entries = self.moved.pop(holder, [])
        threads = []

        def one(r, origin, before):
            if getattr(r, 'task_id', ''):
                r.state = RobotState.WAITING
                n.events.info('동선 대피 해제 · 작업 재개', robot_id=r.id, task_id=r.task_id, category='evacuation')
                r.yield_req = False
                return
            ok = bool(origin) and n.mover.go(r, origin)
            if ok and n.ops.stop_confirmed(r):
                r.state = RobotState.CHARGING if origin == r.home else (
                    before if before not in (RobotState.MOVING, RobotState.YIELDING) else RobotState.WAITING)
                n.events.info(f'대피 복귀 → {origin}', robot_id=r.id, category='evacuation')
                r.yield_req = False
            else:
                n.events.error('대피 복귀 정지 미확인 · 작업 재개 안 함 · 확인 필요', robot_id=r.id,
                               category='evacuation')
        for r, origin, before in entries:
            threads.append(threading.Thread(target=one, args=(r, origin, before), daemon=True))
        for t in threads:
            t.start()
        for t in threads:
            t.join()
