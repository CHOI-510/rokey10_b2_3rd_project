"""Vehicle sweep geometry and live occupancy checks in the map frame."""
import json
import math
import time

from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from repair_common import names
from repair_common.config_loader import ConfigLoader, load_timing


def _hull(points):
    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def half(ordered):
        edge = []
        for point in ordered:
            while len(edge) > 1 and cross(edge[-2], edge[-1], point) <= 0:
                edge.pop()
            edge.append(point)
        return edge[:-1]

    points = sorted(set(points))
    return half(points) + half(reversed(points))


def _overlap(a, b):
    # Both polygons are convex. Touching a boundary counts as occupancy.
    for polygon in (a, b):
        for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]):
            nx, ny = y0 - y1, x1 - x0
            pa = [x * nx + y * ny for x, y in a]
            pb = [x * nx + y * ny for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _sweep(points, length, width, lookahead, margin):
    points = [p for i, p in enumerate(points) if not i or p != points[i - 1]]
    if len(points) < 2:
        raise ValueError('차량 경유점 부족')
    half_l, half_w = length / 2 + margin, width / 2 + margin
    radius = math.hypot(half_l, half_w)
    # Circumscribed octagon covers all headings within each turning window.
    corner_radius = radius / math.cos(math.pi / 8)
    turn_body = [(corner_radius * math.cos(i * math.pi / 4),
                  corner_radius * math.sin(i * math.pi / 4)) for i in range(8)]
    stations, directions = [0.0], []
    for a, b in zip(points, points[1:]):
        distance = math.dist(a, b)
        stations.append(stations[-1] + distance)
        directions.append(((b[0] - a[0]) / distance, (b[1] - a[1]) / distance))
    turns = [0.0, stations[-1]]
    turns.extend(stations[i] for i in range(1, len(directions))
                 if math.dist(directions[i - 1], directions[i]) > 1e-6)
    turn_reach = lookahead + radius
    windows = []
    for turn in sorted(turns):
        lo, hi = turn - turn_reach, turn + turn_reach
        if windows and lo <= windows[-1][1]:
            windows[-1] = windows[-1][0], hi
        else:
            windows.append((lo, hi))
    regions = []
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = directions[i]
        body = [(dx * x - dy * y, dy * x + dx * y)
                for x in (-half_l, half_l) for y in (-half_w, half_w)]
        regions.append(_hull([(px + x, py + y) for px, py in (a, b) for x, y in body]))
        for start, end in windows:
            lo = max(stations[i], start)
            hi = min(stations[i + 1], end)
            if lo <= hi:
                centers = [(a[0] + dx * (s - stations[i]), a[1] + dy * (s - stations[i]))
                           for s in (lo, hi)]
                regions.append(_hull([(px + x, py + y) for px, py in centers for x, y in turn_body]))
    return regions


class VehicleInterlock:
    def __init__(self, node, vehicle_ids, config):
        self.node = node
        self.max_pose_age = float(config['max_pose_age_s'])
        self.max_pose_wall = float(config.get('max_pose_wall_s', load_timing()['vehicle_interlock_wall_s']))
        self.max_route_age = float(config['max_route_age_s'])
        self.margin = float(config['safety_margin_m'])
        if not all(math.isfinite(v) and v > 0
                   for v in (self.max_pose_age, self.max_pose_wall, self.max_route_age, self.margin)):
            raise ValueError('차량 동선 인터록 설정은 양수여야 합니다')
        self.footprint = _hull([tuple(p) for p in ConfigLoader().load('safety/navigation.yaml')['footprint_m']])
        self.routes = {}
        self.pose_sim_time = config['pose_sim_time']
        self.clock_sample = None
        if self.pose_sim_time:
            node.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data,
                                     callback_group=node.cb)
        for eid in vehicle_ids:
            node.create_subscription(String, names.ns(eid, names.VEHICLE_ROUTES),
                                     lambda msg, eid=eid: self._on_route(eid, msg), 1,
                                     callback_group=node.cb)

    def _on_clock(self, msg):
        self.clock_sample = (time.monotonic(), msg.clock.sec * 1_000_000_000 + msg.clock.nanosec)

    def _on_route(self, eid, msg):
        self.routes[eid] = time.monotonic(), msg.data

    def route(self, eid, lift, op):
        sample = self.routes.get(eid)
        if sample is None or time.monotonic() - sample[0] > self.max_route_age:
            raise ValueError(f'{eid} 실시간 차량 경로 정보 없음 또는 만료')
        payload = json.loads(sample[1])
        length, width, lookahead = (float(payload[k]) for k in ('length_m', 'width_m', 'lookahead_m'))
        if not all(math.isfinite(v) and v > 0 for v in (length, width, lookahead)):
            raise ValueError('차량 치수 또는 경로 설정 오류')
        points = [tuple(map(float, point)) for point in payload['routes'][lift][op]]
        if any(len(p) != 2 or not all(map(math.isfinite, p)) for p in points):
            raise ValueError('차량 경유점 좌표 오류')
        return sample[1], _sweep(points, length, width, lookahead, self.margin)

    def route_current(self, eid, payload):
        sample = self.routes.get(eid)
        return (sample is not None and time.monotonic() - sample[0] <= self.max_route_age
                and sample[1] == payload)

    def pose_in_regions(self, x: float, y: float, yaw: float, regions) -> bool:
        if not regions or not all(math.isfinite(v) for v in (x, y, yaw)):
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        footprint = [(x + c * u - s * v, y + s * u + c * v) for u, v in self.footprint]
        return any(_overlap(footprint, area) for area in regions)

    def _clock_now(self, now: float):
        if not self.pose_sim_time:
            return time.time_ns(), ''
        sample = self.clock_sample
        if sample is None or now - sample[0] > self.max_pose_wall:
            return None, f'로봇 위치 시간 기준 없음 또는 만료 [{", ".join(sorted(self.node.robots))}]'
        return sample[1], ''

    def occupied_robots(self, regions) -> tuple[list, list]:
        now = time.monotonic()
        clock_now, err = self._clock_now(now)
        if err:
            return [], sorted(self.node.robots)
        occupied, unknown = [], []
        wall_limit = self.max_pose_wall if self.pose_sim_time else self.max_pose_age
        for rid, robot in self.node.robots.items():
            sample = getattr(robot, 'map_pose_sample', None)
            if sample is None:
                unknown.append(rid)
                continue
            received, stamp, x, y, yaw = sample
            source_age = (clock_now - stamp) / 1e9
            if now - received > wall_limit or not -0.25 <= source_age <= self.max_pose_age:
                unknown.append(rid)
                continue
            if self.pose_in_regions(x, y, yaw, regions):
                occupied.append(robot)
        return occupied, unknown

    def occupancy(self, regions):
        clock_now, err = self._clock_now(time.monotonic())
        if err:
            return err
        del clock_now
        occupied_objs, unknown = self.occupied_robots(regions)
        occupied = [r.id for r in occupied_objs]
        reasons = []
        if occupied:
            reasons.append(f'차량 이동 예상 경로에 {", ".join(sorted(occupied))}이 있습니다.\n'
                           '로봇이 안전 영역으로 이동한 후 다시 요청해주세요.')
        if unknown:
            reasons.append(f'로봇 위치 정보 없음 또는 만료 [{", ".join(sorted(unknown))}]')
        return '\n'.join(reasons)
