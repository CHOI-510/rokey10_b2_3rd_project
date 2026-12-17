"""장소 예약 (관제 내부 교통 정리 · RMF 없을 때의 최소 버전).

- 로봇은 목적지를 '예약'해야 출발한다. 한 장소에는 한 로봇만.
- 이미 누가 쓰고 있으면 그 장소의 wait 지점(locations.yaml 의 wait)으로 가서 기다린다.
  wait 지점도 차 있으면 지금 자리에서 기다린다.
- 출발하는 순간 이전 장소 예약은 풀린다.
- 작업장 대기 칸(park)에 서 있는 로봇은 wait 지점으로 옮기지 않고 그 자리에서 기다린다.
경로 자체는 Nav2(A* 계열 플래너)가 짜고, 서로 마주치면 LiDAR 로 피한다.
- 구역(zone · locations.yaml zones): 차량처럼 로봇을 피하지 않는 장비가 움직이는 동안 잠근다.
  잠긴 구역의 places 는 예약 불가 → 로봇은 wait 지점에서 기다린다.
  잠글 때 구역 안(rect) · 구역 장소(places)에 로봇이 있거나 가는 중이면 잠그지 않고 이유를 돌려준다.
★ Open-RMF 를 붙이면 이 역할은 RMF traffic schedule 로 넘어간다.
"""
import threading
import time

from repair_interfaces.msg import RobotState

WAIT_POLL = 0.5


class Reservations:
    def __init__(self, zones: dict = None):
        self._lock = threading.Lock()
        self.vehicle_owner = ''
        self.local_moves = set()
        self.unconfirmed_moves = set()
        self.transports = {}
        self.owner = {}            # 장소 → robot_id
        self.zones = {z: dict(c or {}) for z, c in (zones or {}).items()}
        self.zone_owner = {}       # 구역 → 잠근 장비 id
        self.place_zones = {}      # 장소 → [구역]
        self.transit = set()       # 경로를 관제가 모르는 이동(RMF) 중 · 정지 미확인 로봇
        self._held = set()         # transit 중 정지 미확인 · 다른 로봇의 새 RMF 이동도 보류
        # L3-A (기본 꺼짐): 잠긴 구역을 RMF lane closure 로 알리고, 닫힘이 확인되면 다른 로봇은 계속 달린다.
        self.zone_lanes = False
        self.lanes_synced = lambda: True       # rmf_backend 가 lane_ack 로 채운다
        self.on_zones_changed = None           # rmf_backend 가 zone_locks 발행 함수로 채운다 (lock 밖에서 호출)
        self.lane_margin = 1.5                 # 이동 중 로봇이 rect 를 이만큼 넓힌 범위 안이면 잠금 거절 (m)
        for z, c in self.zones.items():
            for p in c.get('places') or []:
                self.place_zones.setdefault(p, []).append(z)

    def label(self, zone: str) -> str:
        return self.zones.get(zone, {}).get('label', zone)

    def _zone_lock_of(self, loc):
        """그 장소를 막고 있는 (구역, 장비) · 없으면 None. lock 안에서."""
        for z in self.place_zones.get(loc, []):
            h = self.zone_owner.get(z)
            if h:
                return z, h
        return None

    def blocker(self, loc: str) -> str:
        """화면 · 로그용: 그 장소를 막고 있는 것 (로봇 id 또는 '장비 · 구역')."""
        with self._lock:
            if self.vehicle_owner:
                return f'{self.vehicle_owner} 차량 동선 예약 중'
            zl = self._zone_lock_of(loc)
            if zl:
                return f'{zl[1]} 이동 중 · {self.label(zl[0])}'
            return self.owner.get(loc) or ''

    def try_acquire(self, loc: str, robot_id: str) -> bool:
        with self._lock:
            if self._zone_lock_of(loc):
                return False
            cur = self.owner.get(loc)
            if cur in (None, robot_id):
                self.owner[loc] = robot_id
                return True
            return False

    def try_start_move(self, loc, robot_id):
        with self._lock:
            if self.vehicle_owner or robot_id in self.local_moves or self._zone_lock_of(loc):
                return False
            if self.owner.get(loc) not in (None, robot_id):
                return False
            self.owner[loc] = robot_id
            self.local_moves.add(robot_id)
            return True

    def finish_move(self, robot_id, confirmed):
        with self._lock:
            self.local_moves.discard(robot_id)
            if confirmed:
                self.unconfirmed_moves.discard(robot_id)
            else:
                self.unconfirmed_moves.add(robot_id)

    def acquire_transport(self, holder, pickup, receiving, pair, robots, extra_zones=()):
        """작업 장소, 관련 장비 구역, 두 복귀 지점을 한 번에 예약한다.
        extra_zones: 함께 잠글 구역 이름 (L3-C 운반 경로 · 없는 이름은 무시). 잠그면 lane closure 로 알린다."""
        with self._lock:
            if self.vehicle_owner:
                return False
            endpoints = {pickup, receiving}
            places = endpoints | {r.home for r in pair}
            members = {r.id for r in pair}
            zones = {z for p in places for z in self.place_zones.get(p, [])}
            zones |= {z for z in extra_zones or () if z in self.zones}
            if any(z in self.zone_owner for z in zones):
                return False
            protected = places | {p for z in zones for p in (self.zones[z].get('places') or [])}
            if any(self.owner.get(p) not in ({None} if p in endpoints else members | {None})
                   for p in protected):
                return False
            if any(self._robot_in(z, r) for z in zones for r in robots if r.id not in members):
                return False
            for p in places:
                self.owner.setdefault(p, holder)
            for z in zones:
                self.zone_owner[z] = holder
            self.transports[holder] = members
        if zones:
            self._zones_changed()
        return True

    def release_transport(self, holder, pair, returned_home=False):
        with self._lock:
            self.transports.pop(holder, None)
            members = {r.id for r in pair}
            for loc, owner in list(self.owner.items()):
                if owner == holder or (returned_home and owner in members):
                    del self.owner[loc]
            mine = [zone for zone, owner in self.zone_owner.items() if owner == holder]
            for zone in mine:
                del self.zone_owner[zone]
            if returned_home:
                for r in pair:
                    self.owner[r.home] = r.id
        if mine:
            self._zones_changed()

    def release_all(self, robot_id: str, keep: str = None):
        with self._lock:
            for loc in [k for k, v in self.owner.items() if v == robot_id and k != keep]:
                del self.owner[loc]

    def snapshot(self) -> dict:
        with self._lock:
            return dict(self.owner)

    # ── 구역 잠금 (장비)
    def hold_transit(self, robot_id: str):
        """끝났는지 모르는 RMF 이동 (정지 미확인 · 재시작) · 동선 구역 잠금과 새 RMF 이동을 막는다."""
        with self._lock:
            self.transit.add(robot_id)
            self._held.add(robot_id)

    def rename_transit(self, old: str, new: str):
        """L3-B: 입찰 중(로봇 미정) 이동이 배정된 로봇의 이동이 된다."""
        with self._lock:
            if old in self.transit:
                self.transit.discard(old)
                self.transit.add(new)

    def end_transit(self, robot_id: str):
        with self._lock:
            self.transit.discard(robot_id)
            self._held.discard(robot_id)

    def start_transit(self, robot_id: str) -> bool:
        """RMF 이동 시작 등록 (lock_zones 와 같은 lock). 로봇 동선 구역이 잠겨 있거나 미확인 이동이 있으면 False.
        정상 이동끼리의 교통 조율은 RMF Schedule 이 맡으므로 함께 달린다."""
        with self._lock:
            if self.vehicle_owner:
                return False
            if self.zone_lanes:
                # 닫힌 lane 은 RMF 가 피해 계획한다 → 닫힘 확인(ack) 전이거나 정지 미확인 이동이 있을 때만 보류
                if self._held or not self.lanes_synced():
                    return False
            elif self._held or any(self.zones[z].get('places') or self.zones[z].get('rect') for z in self.zone_owner):
                return False
            self.transit.add(robot_id)
            return True

    def _moving_near(self, zone, robots):
        """RMF 이동 중 로봇 중 구역 rect 를 lane_margin 만큼 넓힌 범위 안에 있는 것 · 없으면 None. lock 안에서."""
        rect = self.zones.get(zone, {}).get('rect')
        if not rect or len(rect) != 4:
            return None
        x0, y0, x1, y1 = rect
        m = self.lane_margin
        for r in robots:
            if not any(t == r.id or str(t).startswith(f'{r.id}:') for t in self.transit):
                continue
            x, y = getattr(r, 'x', None), getattr(r, 'y', None)
            if x is None or y is None:
                return r, '위치 모름'
            if min(x0, x1) - m <= x <= max(x0, x1) + m and min(y0, y1) - m <= y <= max(y0, y1) + m:
                return r, f'이동 중 · 구역 근처 ({x:.1f}, {y:.1f})'
        return None

    def _zones_changed(self):
        cb = self.on_zones_changed
        if cb is not None:
            cb(self.zone_snapshot())

    def _robot_in(self, zone, robot):
        """로봇이 그 구역에 걸리는 이유 · 없으면 ''. lock 안에서."""
        c = self.zones.get(zone, {})
        places = set(c.get('places') or [])
        for p, rid in self.owner.items():
            if rid == robot.id and p in places and p != robot.location:
                return f'{p} 로 가는 중'
        if robot.location in places:
            return f'{robot.location} 에 있음'
        rect = c.get('rect')
        x, y = getattr(robot, 'x', None), getattr(robot, 'y', None)
        if rect and len(rect) == 4 and x is not None and y is not None:
            x0, y0, x1, y1 = rect
            if min(x0, x1) <= x <= max(x0, x1) and min(y0, y1) <= y <= max(y0, y1):
                return f'동선 안 ({x:.1f}, {y:.1f})'
        return ''

    def robots_in(self, zones, robots, exclude=()):
        """구역 안이거나 구역 장소로 가는 중인 로봇 → [(robot, 이유)] (자동 대피 대상 조회)."""
        with self._lock:
            out = []
            for r in robots:
                if r.id in exclude:
                    continue
                for z in zones:
                    why = self._robot_in(z, r)
                    if why:
                        out.append((r, why))
                        break
            return out

    def lock_zones(self, zones, holder: str, robots, *, vehicle_check=None) -> tuple:
        """구역들을 holder(장비) 이름으로 한꺼번에 잠근다 → (ok, 이유).
        다른 장비가 잠갔거나 로봇이 걸려 있으면 아무것도 잠그지 않는다."""
        zones = [z for z in zones or [] if z in self.zones]
        with self._lock:
            if vehicle_check is not None:
                why = vehicle_check()
                if why:
                    return False, why
                moving = self.local_moves | self.unconfirmed_moves | self.transit
                moving |= {rid for members in self.transports.values() for rid in members}
                if moving:
                    return False, f'로봇 이동 중 또는 정지 미확인 [{", ".join(sorted(moving))}]'
                if self.vehicle_owner not in ('', holder):
                    return False, f'{self.vehicle_owner} 차량 동선 예약 중'
            robot_zones = [z for z in zones if self.zones[z].get('places') or self.zones[z].get('rect')]
            if self.zone_lanes:
                # lane 이 닫히면 RMF 가 재계획한다 → 정지 미확인 이동이 있거나 구역 가까이에서 움직이는 로봇만 거절
                if self._held and robot_zones:
                    return False, f'로봇: {", ".join(sorted(self._held))} 정지 미확인'
                for z in robot_zones:
                    near = self._moving_near(z, robots)
                    if near:
                        return False, f'로봇: {near[0].id}({getattr(near[0], "label", near[0].id)}) - {self.label(z)}, {near[1]}'
            # RMF 가 고른 경로는 어느 구역을 지날지 모른다 → 도착 · 정지가 확인될 때까지 로봇 동선 구역은 못 잠근다
            elif self.transit and robot_zones:
                return False, f'로봇: {", ".join(sorted(self.transit))} RMF 이동 중 또는 정지 미확인'
            for z in zones:
                h = self.zone_owner.get(z)
                if h not in (None, holder):
                    return False, f'{self.label(z)} 사용 중 ({h})'
            hits = []
            for r in robots:
                for z in zones:
                    why = self._robot_in(z, r)
                    if why:
                        hits.append((r, z, why))
                        break
            if hits:
                who = ', '.join(f'{r.id}({getattr(r, "label", r.id)}) - {self.label(z)}, {why}' for r, z, why in hits)
                return False, f'로봇: {who}'
            for z in zones:
                self.zone_owner[z] = holder
            if vehicle_check is not None:
                self.vehicle_owner = holder
        self._zones_changed()
        return True, ''

    def unlock_zones(self, holder: str):
        with self._lock:
            if self.vehicle_owner == holder:
                self.vehicle_owner = ''
            mine = [k for k, v in self.zone_owner.items() if v == holder]
            for z in mine:
                del self.zone_owner[z]
        if mine:
            self._zones_changed()

    def zone_snapshot(self) -> dict:
        with self._lock:
            return dict(self.zone_owner)

    def blocked_places(self) -> dict:
        """잠긴 구역 때문에 못 가는 장소 → 장비 id (화면 표시용)."""
        with self._lock:
            return {p: h for p in self.place_zones for zl in [self._zone_lock_of(p)] if zl for h in [zl[1]]}


def _move(res, robot, loc, drive) -> bool:
    if drive is None:                                   # 관제가 직접 주행: 출발하는 순간 이전 예약 해제
        confirmed = False
        try:
            res.release_all(robot.id, keep=loc)
            ok = robot.move_to(loc)
            # An aborted MoveTo may still be waiting for Nav2 cancellation.
            confirmed = ok or getattr(robot, 'last_message', '') == 'not_sent'
            return ok
        finally:
            res.finish_move(robot.id, confirmed)
    ok = drive(loc)
    if ok:                                              # 실패 · 정지 미확인이면 이전 예약도 그대로 둔다
        res.release_all(robot.id, keep=loc)
    return ok


def go(node, robot, loc: str, check=lambda: None, drive=None) -> bool:
    """예약 → (필요하면 wait 지점에서 대기) → 이동. check() 는 취소 시 예외를 던지는 용도.
    막혀서 기다린 구간은 DB waits 에 한 건으로 남긴다 (어디서 · 누구 때문에 · 몇 초).
    holder 는 점유 로봇 id 또는 '장비 이동 중 · 구역' (구역 잠금). 막히지 않은 이동은 남기지 않는다.
    drive(장소) -> bool 를 주면 그걸로 이동하고 (RMF), 이전 예약은 도착이 확인된 뒤에만 푼다."""
    res = node.reservations
    db = getattr(node, 'db', None)
    acquire = res.try_start_move if drive is None else res.try_acquire
    wait = node.locs['locations'][loc].get('wait')
    parks = {p for w in node.locs.get('workplaces', {}).values() for p in w.get('park', [])}
    told = False
    wait_id = None
    outcome = 'failed'
    try:
        while True:
            try:
                check()
            except Exception:
                outcome = 'canceled'
                raise
            if acquire(loc, robot.id):
                outcome = 'acquired'
                if wait_id is not None:
                    db.wait_ended(wait_id, outcome)       # 이동 시간은 대기에 넣지 않는다
                    wait_id = None
                return _move(res, robot, loc, drive)
            holder = res.blocker(loc)
            if db is not None and wait_id is None and not told:
                wait_id = db.wait_started(robot.task_id, robot.id, loc, holder or '')   # 실패하면 None
            if wait and robot.location != wait and robot.location not in parks and acquire(wait, robot.id):
                if not _move(res, robot, wait, drive):
                    return False
            robot.state = RobotState.WAITING
            if not told:
                node.events.info(f'{loc} 사용 중 ({holder}) → 대기', robot_id=robot.id, task_id=robot.task_id)
                told = True
            time.sleep(WAIT_POLL)
    finally:
        if wait_id is not None:
            db.wait_ended(wait_id, outcome)
