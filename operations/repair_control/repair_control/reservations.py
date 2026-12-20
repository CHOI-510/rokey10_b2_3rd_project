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
import math
from pathlib import Path
import threading
import time

from repair_interfaces.msg import RobotState

from repair_common.config_loader import ConfigLoader, load_timing, location_xyyaw
from .vehicle_interlock import (
    point_in_regions, polyline_intersects_regions, rect_polygon, stage_before_regions,
)

WAIT_POLL = 0.5
DEFAULT_ROBOT_RADIUS = math.hypot(0.52, 0.42)
_MAP_CHECKER_LOCK = threading.Lock()
_MAP_CHECKER = None
_MAP_CHECKED = False


def default_map_free_fn():
    """Return a cached collision-map free-space predicate when shop_collision.pgm is present."""
    global _MAP_CHECKER, _MAP_CHECKED
    with _MAP_CHECKER_LOCK:
        if _MAP_CHECKED:
            return _MAP_CHECKER
        _MAP_CHECKED = True
        try:
            yaml_path = None
            try:
                from ament_index_python.packages import get_package_share_directory
                cand = Path(get_package_share_directory('repair_navigation')) / 'maps/shop_collision.yaml'
                if cand.is_file():
                    yaml_path = cand
            except Exception:
                pass
            if yaml_path is None:
                cand = Path(__file__).resolve().parents[3] / 'robotics/repair_navigation/maps/shop_collision.yaml'
                if cand.is_file():
                    yaml_path = cand
            if yaml_path is None:
                return None
            import yaml
            meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
            pgm_path = yaml_path.parent / meta['image']
            raw = pgm_path.read_bytes()
            idx = 0

            def _next_token():
                nonlocal idx
                n = len(raw)
                while idx < n:
                    if raw[idx:idx + 1] in b' \t\r\n':
                        idx += 1
                    elif raw[idx:idx + 1] == b'#':
                        nl = raw.find(b'\n', idx)
                        idx = n if nl < 0 else nl + 1
                    else:
                        break
                start = idx
                while idx < n and raw[idx:idx + 1] not in b' \t\r\n':
                    idx += 1
                return raw[start:idx].decode('ascii')

            magic = _next_token()
            width, height, maxval = int(_next_token()), int(_next_token()), int(_next_token())
            if magic != 'P5' or maxval <= 0 or maxval > 255:
                return None
            idx += 1
            data = raw[idx:idx + width * height]
            if len(data) != width * height:
                return None
            res = float(meta['resolution'])
            ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
            occ_thresh = float(meta.get('occupied_thresh', 0.65))
            negate = int(meta.get('negate', 0))

            def is_free(x: float, y: float, radius_m: float) -> bool:
                cx = (x - ox) / res
                cy = height - 1 - (y - oy) / res
                r_cells = int(math.ceil(radius_m / res))
                ix0, ix1 = int(math.floor(cx)) - r_cells, int(math.ceil(cx)) + r_cells
                iy0, iy1 = int(math.floor(cy)) - r_cells, int(math.ceil(cy)) + r_cells
                if ix0 < 0 or iy0 < 0 or ix1 >= width or iy1 >= height:
                    return False
                r2 = (radius_m / res) ** 2
                for py in range(iy0, iy1 + 1):
                    dy = py - cy
                    row_off = py * width
                    for px in range(ix0, ix1 + 1):
                        dx = px - cx
                        if dx * dx + dy * dy > r2:
                            continue
                        val = data[row_off + px] / float(maxval)
                        occ = val if negate else (1.0 - val)
                        if occ >= occ_thresh or 0.196 < occ < occ_thresh:
                            return False
                return True

            _MAP_CHECKER = is_free
        except Exception:
            _MAP_CHECKER = None
        return _MAP_CHECKER


class Reservations:
    def __init__(self, zones: dict = None, corridors: dict = None, robot_radii: dict = None, free_fn=None):
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self.vehicle_owner = ''
        self.vehicle_regions = {}  # holder → list of convex polygons (locked zone rects + sweep)
        self.local_moves = set()
        self.unconfirmed_moves = set()
        self.move_routes = {}      # robot_id → (dest_loc, points_xy)
        self.transports = {}
        self.owner = {}            # 장소 → robot_id
        self.zones = {z: dict(c or {}) for z, c in (zones or {}).items()}
        self.zone_owner = {}       # 구역 → 잠근 장비 id
        self.place_zones = {}      # 장소 → [구역]
        self.corridors = {c: dict(cfg or {}) for c, cfg in (corridors or {}).items()}
        self.corridor_places = {}  # 장소 → [병목 구간]
        self.corridor_owner = {}   # 병목 구간 → robot_id (이동 중인 동안만 점유)
        self.robot_radii = dict(robot_radii or {'robot3': math.hypot(0.67, 0.42)})
        self.free_fn = free_fn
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
        for c, cfg in self.corridors.items():
            for p in cfg.get('places') or []:
                self.corridor_places.setdefault(p, []).append(c)

    def label(self, zone: str) -> str:
        return self.zones.get(zone, {}).get('label', zone)

    def _zone_lock_of(self, loc):
        """그 장소를 막고 있는 (구역, 장비) · 없으면 None. lock 안에서."""
        for z in self.place_zones.get(loc, []):
            h = self.zone_owner.get(z)
            if h:
                return z, h
        return None

    def blocker(self, loc: str, origin_loc: str = '') -> str:
        """화면 · 로그용: 그 장소를 막고 있는 것 (로봇 id 또는 '장비 · 구역')."""
        with self._lock:
            zl = self._zone_lock_of(loc)
            if zl:
                return f'{zl[1]} 이동 중 · {self.label(zl[0])}'
            corridor_ids = self._corridors_for(origin_loc, loc) if origin_loc else self.corridor_places.get(loc, ())
            for c in corridor_ids:
                holder = self.corridor_owner.get(c)
                if holder:
                    return f'{holder} 병목 통로 이동 중 · {self.corridors[c].get("label", c)}'
            owner = self.owner.get(loc)
            if owner:
                return owner
            if self.vehicle_owner:
                return f'{self.vehicle_owner} 차량 동선 예약 중'
            return ''

    def robot_radius(self, robot_id: str) -> float:
        return float(self.robot_radii.get(robot_id, DEFAULT_ROBOT_RADIUS))

    def _active_vehicle_regions(self) -> list:
        """Active vehicle swept regions + locked zone rects (must hold self._lock)."""
        regions = []
        for polys in self.vehicle_regions.values():
            regions.extend(polys)
        if not regions and self.vehicle_owner:
            for z, owner in self.zone_owner.items():
                if owner == self.vehicle_owner:
                    rect = self.zones.get(z, {}).get('rect')
                    if rect and len(rect) == 4:
                        regions.append(rect_polygon(rect))
        return regions

    def path_points(self, robot, loc: str, locs: dict) -> list[tuple[float, float]]:
        """Build the planned (current -> waypoints -> target) polyline in map coordinates."""
        if not locs or loc not in (locs.get('locations') or {}):
            return []
        tx, ty, _ = location_xyyaw(locs, loc)
        cur_x = getattr(robot, 'x', None)
        cur_y = getattr(robot, 'y', None)
        if cur_x is None or cur_y is None:
            cur_loc = getattr(robot, 'location', '')
            if cur_loc in (locs.get('locations') or {}):
                cur_x, cur_y, _ = location_xyyaw(locs, cur_loc)
            else:
                return [(tx, ty)]
        pts = [(float(cur_x), float(cur_y))]
        for charge in ('charge_A', 'charge_B', 'charge_C'):
            if charge in locs['locations'] and f'{charge}_wait' in locs['locations']:
                cx, cy, _ = location_xyyaw(locs, charge)
                if math.hypot(cur_x - cx, cur_y - cy) <= 0.65 and math.hypot(tx - cx, ty - cy) > 0.65:
                    wx, wy, _ = location_xyyaw(locs, f'{charge}_wait')
                    if math.hypot(tx - wx, ty - wy) > 0.01:
                        pts.append((wx, wy))
                    break
        for tray, corridor in (locs.get('lift_route_corridors') or {}).items():
            wp_name = corridor.get('waypoint')
            if not wp_name or wp_name not in locs['locations']:
                continue
            wx, wy, _ = location_xyyaw(locs, wp_name)
            low_x, high_x = corridor['exit_x']
            exit_y = corridor['exit_y_min']
            if low_x <= cur_x <= high_x and cur_y > exit_y:
                if not (low_x <= tx <= high_x and ty > exit_y) and math.hypot(tx - wx, ty - wy) > 0.01:
                    pts.append((wx, wy))
            tray_x, tray_y, _ = location_xyyaw(locs, tray)
            if math.hypot(tx - tray_x, ty - tray_y) <= 0.01:
                en_low, en_high = corridor['entry_x']
                if cur_y < corridor['entry_y_min'] or not en_low <= cur_x <= en_high:
                    pts.append((wx, wy))
        for charge in ('charge_A', 'charge_B', 'charge_C'):
            if charge == loc and f'{charge}_wait' in locs['locations']:
                wx, wy, _ = location_xyyaw(locs, f'{charge}_wait')
                pts.append((wx, wy))
                break
        pts.append((tx, ty))
        dedup = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - dedup[-1][0], p[1] - dedup[-1][1]) > 1e-4:
                dedup.append(p)
        return dedup

    def vehicle_blocks_path(self, robot_id: str, loc: str, path_xy) -> bool:
        with self._lock:
            if self._zone_lock_of(loc):
                return True
            regions = self._active_vehicle_regions()
            if not regions:
                return bool(self.vehicle_owner)
            if not path_xy:
                return True
            return polyline_intersects_regions(path_xy, regions, self.robot_radius(robot_id))

    def vehicle_stage_pose(self, robot, loc: str, locs: dict, radius: float = None):
        """Return safe staging (x, y, yaw) outside active vehicle regions, or None to wait in place."""
        pts = self.path_points(robot, loc, locs)
        if len(pts) < 2:
            return None
        rad = float(radius if radius is not None else self.robot_radius(robot.id))
        with self._lock:
            regions = self._active_vehicle_regions()
        if not regions:
            return None
        free_fn = self.free_fn if self.free_fn is not None else default_map_free_fn()
        return stage_before_regions(pts, regions, rad, margin_m=0.65, is_free_fn=free_fn)

    def _corridors_for(self, origin_loc: str, dest_loc: str) -> list[str]:
        seen = set()
        out = []
        for c in self.corridor_places.get(dest_loc, ()):
            if c not in seen:
                seen.add(c)
                out.append(c)
        # Exit holding applies to narrow lift/charger bays, not wide west stock departure across the shop.
        for c in self.corridor_places.get(origin_loc, ()):
            if c != 'corridor_stock_west' and c not in seen:
                seen.add(c)
                out.append(c)
        return out

    def wait_tick(self, timeout: float = WAIT_POLL):
        with self._cv:
            self._cv.wait(timeout)

    def try_acquire(self, loc: str, robot_id: str) -> bool:
        with self._lock:
            if self._zone_lock_of(loc):
                return False
            cur = self.owner.get(loc)
            if cur in (None, robot_id):
                self.owner[loc] = robot_id
                return True
            return False

    def try_start_move(self, loc, robot_id, *, origin_loc='', path_xy=None, hold_loc=True):
        with self._lock:
            if robot_id in self.local_moves or self._zone_lock_of(loc):
                return False
            regions = self._active_vehicle_regions()
            if regions:
                if not path_xy or polyline_intersects_regions(path_xy, regions, self.robot_radius(robot_id)):
                    return False
            elif self.vehicle_owner:
                return False
            if hold_loc and self.owner.get(loc) not in (None, robot_id):
                return False
            needed_corridors = self._corridors_for(origin_loc, loc)
            if any(self.corridor_owner.get(c) not in (None, robot_id) for c in needed_corridors):
                return False
            if hold_loc:
                self.owner[loc] = robot_id
            for c in needed_corridors:
                self.corridor_owner[c] = robot_id
            self.local_moves.add(robot_id)
            if path_xy is not None:
                self.move_routes[robot_id] = (loc, list(path_xy))
            return True

    def finish_move(self, robot_id, confirmed):
        with self._lock:
            self.local_moves.discard(robot_id)
            self.move_routes.pop(robot_id, None)
            for c, holder in list(self.corridor_owner.items()):
                if holder == robot_id:
                    del self.corridor_owner[c]
            if confirmed:
                self.unconfirmed_moves.discard(robot_id)
            else:
                self.unconfirmed_moves.add(robot_id)
            self._cv.notify_all()

    def confirm_stop(self, robot_id: str):
        with self._lock:
            self.unconfirmed_moves.discard(robot_id)
            self._cv.notify_all()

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
            self._cv.notify_all()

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

    def lock_zones(self, zones, holder: str, robots, *, vehicle_check=None, sweep_regions=None,
                   out_preempt: list = None) -> tuple:
        """구역들을 holder(장비) 이름으로 한꺼번에 잠근다 → (ok, 이유).
        다른 장비가 잠갔거나 로봇이 걸려 있으면 아무것도 잠그지 않는다.
        차량 동선 잠금 시 구역 밖 주행 중 접근 로봇은 out_preempt 로 넘겨 구역 앞에서 정지시킨다."""
        zones = [z for z in zones or [] if z in self.zones]
        with self._lock:
            all_regions = list(sweep_regions or ()) + [
                rect_polygon(self.zones[z]['rect'])
                for z in zones if len(self.zones[z].get('rect') or ()) == 4
            ]
            for z in zones:
                h = self.zone_owner.get(z)
                if h not in (None, holder):
                    return False, f'{self.label(z)} 사용 중 ({h})'
            if vehicle_check is not None:
                why = vehicle_check()
                if why:
                    return False, why
                blocking = self.unconfirmed_moves | self.transit
                blocking |= {rid for members in self.transports.values() for rid in members}
                if blocking:
                    return False, f'로봇 정지 미확인 또는 협동 이동 중 [{", ".join(sorted(blocking))}]'
                if self.vehicle_owner not in ('', holder):
                    return False, f'{self.vehicle_owner} 차량 동선 예약 중'
                for rid in sorted(self.local_moves):
                    if out_preempt is None:
                        return False, f'로봇 이동 중 [{rid}]'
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
            hits = []
            preempt_candidates = []
            for r in robots:
                if vehicle_check is not None and r.id in self.local_moves:
                    in_locked_rect = False
                    for z in zones:
                        rect = self.zones[z].get('rect')
                        rx, ry = getattr(r, 'x', None), getattr(r, 'y', None)
                        if rect and len(rect) == 4 and rx is not None and ry is not None:
                            if point_in_regions(float(rx), float(ry), [rect_polygon(rect)], self.robot_radius(r.id)):
                                hits.append((r, z, f'동선 안 ({rx:.1f}, {ry:.1f})'))
                                in_locked_rect = True
                                break
                    if in_locked_rect:
                        continue
                    route_entry = self.move_routes.get(r.id)
                    route_dest, route_pts = route_entry if route_entry else ('', None)
                    intersects = (
                        not route_pts
                        or polyline_intersects_regions(route_pts, all_regions, self.robot_radius(r.id))
                        or any(route_dest in (self.zones[z].get('places') or ()) for z in zones)
                    )
                    if intersects:
                        preempt_candidates.append(r)
                    continue
                matched = False
                for z in zones:
                    why = self._robot_in(z, r)
                    if why:
                        hits.append((r, z, why))
                        matched = True
                        break
                if not matched and vehicle_check is not None:
                    for z in zones:
                        rect = self.zones[z].get('rect')
                        rx, ry = getattr(r, 'x', None), getattr(r, 'y', None)
                        if rect and len(rect) == 4 and rx is not None and ry is not None:
                            if point_in_regions(float(rx), float(ry), [rect_polygon(rect)], self.robot_radius(r.id)):
                                hits.append((r, z, f'동선 안 ({rx:.1f}, {ry:.1f})'))
                                break
            if hits:
                who = ', '.join(f'{r.id}({getattr(r, "label", r.id)}) - {self.label(z)}, {why}' for r, z, why in hits)
                return False, f'로봇: {who}'
            if out_preempt is not None:
                out_preempt.extend(preempt_candidates)
            for z in zones:
                self.zone_owner[z] = holder
            if vehicle_check is not None:
                self.vehicle_owner = holder
                if all_regions:
                    self.vehicle_regions[holder] = all_regions
        self._zones_changed()
        return True, ''

    def unlock_zones(self, holder: str):
        with self._lock:
            if self.vehicle_owner == holder:
                self.vehicle_owner = ''
            self.vehicle_regions.pop(holder, None)
            mine = [k for k, v in self.zone_owner.items() if v == holder]
            for z in mine:
                del self.zone_owner[z]
            self._cv.notify_all()
        if mine:
            self._zones_changed()

    def zone_snapshot(self) -> dict:
        with self._lock:
            return dict(self.zone_owner)

    def blocked_places(self) -> dict:
        """잠긴 구역 때문에 못 가는 장소 → 장비 id (화면 표시용)."""
        with self._lock:
            return {p: h for p in self.place_zones for zl in [self._zone_lock_of(p)] if zl for h in [zl[1]]}


def _move(res, robot, loc, drive, *, release_on_start=True) -> bool:
    if drive is None:                                   # 관제가 직접 주행: 출발하는 순간 이전 예약 해제
        confirmed = False
        try:
            if release_on_start:
                res.release_all(robot.id, keep=loc)
            ok = robot.move_to(loc)
            # An aborted MoveTo may still be waiting for Nav2 cancellation.
            preempted = getattr(robot, 'vehicle_preempted', False)
            confirmed = ok or preempted or getattr(robot, 'last_message', '') == 'not_sent'
            return ok
        finally:
            res.finish_move(robot.id, confirmed)
    ok = drive(loc)
    if ok:                                              # 실패 · 정지 미확인이면 이전 예약도 그대로 둔다
        res.release_all(robot.id, keep=loc)
    return ok


def _move_pose(res, robot, label: str, pose, *, mode: str = 'WAIT') -> bool:
    confirmed = False
    try:
        res.release_all(robot.id)
        try:
            ok = robot.move_to_pose(label, pose, mode=mode)
        except TypeError:
            ok = robot.move_to_pose(label, pose)
        preempted = getattr(robot, 'vehicle_preempted', False)
        confirmed = ok or preempted or getattr(robot, 'last_message', '') == 'not_sent'
        return ok
    finally:
        res.finish_move(robot.id, confirmed)


def _confirm_stopped(node, robot, timeout: float = 1.5) -> bool:
    ops = getattr(node, 'ops', None)
    if ops is None or not hasattr(ops, 'stop_confirmed'):
        return True
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if ops.stop_confirmed(robot):
            return True
        time.sleep(0.05)
    return ops.stop_confirmed(robot)


MAX_ENCOUNTER_RETRIES = 8


def _base_loc(loc: str) -> str:
    return (loc or '').split(':', 1)[0]


def _is_encounter_abort(robot) -> bool:
    msg = getattr(robot, 'last_message', '') or ''
    return (
        'No safe encounter maneuver' in msg
        or 'Encounter ' in msg
        or (msg.startswith('Nav2 returned status') and 'during yield' in msg)
    )


def _encounter_backoff_s(robot, attempt: int) -> float:
    rid = getattr(robot, 'id', '') or ''
    digits = ''.join(ch for ch in rid if ch.isdigit())
    idx = max(0, int(digits) - 1) if digits else (sum(map(ord, rid)) % 4)
    wall_age = float(load_timing().get('sensor_freshness_s', {}).get('wall_age_s', 0.35))
    scale = max(1.0, min(3.5, wall_age / 0.7))
    role_offset = 0.0 if getattr(robot, 'holding', '') else (0.3 if getattr(robot, 'task_id', '') else 0.8)
    return (0.5 + role_offset + 1.8 * idx + 0.35 * min(attempt, 4)) * scale


def _wait_interruptible(res, check, duration_s: float) -> None:
    end = time.monotonic() + max(0.0, duration_s)
    while True:
        check()
        rem = end - time.monotonic()
        if rem <= 0.0:
            return
        res.wait_tick(min(WAIT_POLL, rem))


def go(node, robot, loc: str, check=lambda: None, drive=None) -> bool:
    """예약 → (필요하면 차량 구역 앞 · wait 지점에서 정지·대기) → 이동.
    check() 는 취소 시 예외를 던지는 용도.
    막혀서 기다린 구간은 DB waits 에 한 건으로 남긴다 (어디서 · 누구 때문에 · 몇 초).
    holder 는 점유 로봇 id 또는 '장비 이동 중 · 구역' (구역 잠금). 막히지 않은 이동은 남기지 않는다.
    drive(장소) -> bool 를 주면 그걸로 이동하고 (RMF), 이전 예약은 도착이 확인된 뒤에만 푼다."""
    res = node.reservations
    db = getattr(node, 'db', None)
    wait = node.locs['locations'][loc].get('wait')
    parks = {p for w in node.locs.get('workplaces', {}).values() for p in w.get('park', [])}
    told = False
    staged_for_vehicle = False
    encounter_retries = 0
    wait_id = None
    outcome = 'failed'
    try:
        while True:
            try:
                check()
            except Exception:
                outcome = 'canceled'
                raise
            origin_loc = _base_loc(getattr(robot, 'location', ''))
            if drive is None:
                path_xy = res.path_points(robot, loc, node.locs)
                acquired = res.try_start_move(loc, robot.id, origin_loc=origin_loc, path_xy=path_xy)
            else:
                path_xy = []
                acquired = res.try_acquire(loc, robot.id)
            if acquired:
                outcome = 'acquired'
                if wait_id is not None:
                    db.wait_ended(wait_id, outcome)       # 이동 시간은 대기에 넣지 않는다
                    wait_id = None
                ok = _move(res, robot, loc, drive)
                if not ok and getattr(robot, 'vehicle_preempted', False):
                    if _confirm_stopped(node, robot):
                        res.confirm_stop(robot.id)
                    robot.vehicle_preempted = False
                    res.release_all(robot.id)
                    robot.state = RobotState.WAITING
                    node.events.info(f'{loc} 이동 중 차량 동선 활성화 → 구역 앞 정지·대기',
                                     robot_id=robot.id, task_id=robot.task_id)
                    told = True
                    staged_for_vehicle = True
                    continue
                if not ok and drive is None and _is_encounter_abort(robot) and encounter_retries < MAX_ENCOUNTER_RETRIES:
                    if not _confirm_stopped(node, robot):
                        return False
                    res.confirm_stop(robot.id)
                    res.release_all(robot.id)
                    encounter_retries += 1
                    backoff = _encounter_backoff_s(robot, encounter_retries)
                    robot.state = RobotState.WAITING
                    node.events.info(
                        f'{loc} 교행 회피 재조율 ({encounter_retries}/{MAX_ENCOUNTER_RETRIES}) → {backoff:.1f}s 대기 후 재개',
                        robot_id=robot.id, task_id=robot.task_id,
                    )
                    _wait_interruptible(res, check, backoff)
                    continue
                return ok
            holder = res.blocker(loc, origin_loc=origin_loc)
            if db is not None and wait_id is None and not told:
                wait_id = db.wait_started(robot.task_id, robot.id, loc, holder or '')   # 실패하면 None
            vehicle_blocked = (drive is None and res.vehicle_blocks_path(robot.id, loc, path_xy))
            if vehicle_blocked:
                if not staged_for_vehicle and hasattr(robot, 'move_to_pose'):
                    stage_pose = res.vehicle_stage_pose(robot, loc, node.locs)
                    if stage_pose is not None:
                        stage_path = [path_xy[0], (stage_pose[0], stage_pose[1])]
                        stage_label = f'{loc}:vehicle_wait'
                        if res.try_start_move(stage_label, robot.id, origin_loc=origin_loc,
                                              path_xy=stage_path, hold_loc=False):
                            node.events.info(f'{loc} 경로 차량 구역 겹침 → 진입 전 안전 지점 이동',
                                             robot_id=robot.id, task_id=robot.task_id)
                            moved_stage = _move_pose(res, robot, stage_label, stage_pose)
                            if _confirm_stopped(node, robot):
                                res.confirm_stop(robot.id)
                            if getattr(robot, 'vehicle_preempted', False):
                                robot.vehicle_preempted = False
                            if moved_stage:
                                staged_for_vehicle = True
                            elif _is_encounter_abort(robot) and encounter_retries < MAX_ENCOUNTER_RETRIES:
                                encounter_retries += 1
                                robot.state = RobotState.WAITING
                                _wait_interruptible(res, check, _encounter_backoff_s(robot, encounter_retries))
                                continue
                robot.state = RobotState.WAITING
                if not told:
                    node.events.info(f'{loc} 차량 동선 겹침 ({holder}) → 구역 앞 정지·대기',
                                     robot_id=robot.id, task_id=robot.task_id)
                    told = True
                res.wait_tick(WAIT_POLL)
                continue
            if wait and robot.location != wait and robot.location not in parks:
                if drive is None:
                    wait_path = res.path_points(robot, wait, node.locs)
                    wait_ok = res.try_start_move(wait, robot.id, origin_loc=origin_loc,
                                                 path_xy=wait_path)
                else:
                    wait_ok = res.try_acquire(wait, robot.id)
                if wait_ok:
                    if not _move(res, robot, wait, drive):
                        if getattr(robot, 'vehicle_preempted', False):
                            if _confirm_stopped(node, robot):
                                res.confirm_stop(robot.id)
                            robot.vehicle_preempted = False
                            res.release_all(robot.id)
                            robot.state = RobotState.WAITING
                            told = True
                            staged_for_vehicle = True
                            continue
                        if drive is None and _is_encounter_abort(robot) and encounter_retries < MAX_ENCOUNTER_RETRIES:
                            if not _confirm_stopped(node, robot):
                                return False
                            res.confirm_stop(robot.id)
                            res.release_all(robot.id)
                            encounter_retries += 1
                            robot.state = RobotState.WAITING
                            _wait_interruptible(res, check, _encounter_backoff_s(robot, encounter_retries))
                            continue
                        return False
            robot.state = RobotState.WAITING
            if not told:
                node.events.info(f'{loc} 사용 중 ({holder}) → 대기', robot_id=robot.id, task_id=robot.task_id)
                told = True
            res.wait_tick(WAIT_POLL)
    finally:
        if wait_id is not None:
            db.wait_ended(wait_id, outcome)
