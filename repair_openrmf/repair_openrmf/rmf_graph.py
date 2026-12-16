"""Generate a clearance-checked, explicitly authored RMF graph and manifest."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt


def load(path):
    return yaml.safe_load(path.read_text())


class Raster:
    def __init__(self, path):
        meta = load(path)
        self.image_path = path.parent / meta['image']
        self.pixels = np.asarray(Image.open(self.image_path).convert('L'))
        self.res = float(meta['resolution'])
        self.x, self.y, self.yaw = map(float, meta['origin'])
        occupancy = self.pixels.astype(float) / 255
        if not meta['negate']:
            occupancy = 1 - occupancy
        self.free = occupancy <= meta['free_thresh']
        self.clearance = distance_transform_edt(np.pad(self.free, 1))[1:-1, 1:-1] * self.res

    def cell(self, points):
        # Same map transform and inverted image Y as location_editor.py.
        dx, dy = (np.asarray(points) - (self.x, self.y)).T
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        col = np.floor((c * dx + s * dy) / self.res).astype(int)
        row = self.free.shape[0] - 1 - np.floor((-s * dx + c * dy) / self.res).astype(int)
        inside = ((row >= 0) & (col >= 0) & (row < self.free.shape[0]) & (col < self.free.shape[1]))
        if not inside.all():
            raise ValueError('Route sample outside map image')
        return row, col

    def lane(self, start, end, radius, half, heading):
        distance = math.dist(start, end)
        if distance < self.res:
            raise ValueError('Coincident graph vertices')
        subdivisions = math.ceil(distance / (self.res / 2))
        points = np.linspace(start, end, subdivisions + 1)
        nearest = float(self.clearance[self.cell(points)].min())
        if heading is None:
            return nearest - self.res * math.sqrt(2) - self.res / 4 >= radius, nearest
        # Sample a slightly padded rectangle at subcell spacing for a fixed yaw
        # swept candidate. Real planners may rotate outside this rectangle.
        step = self.res / 4
        along, across = (np.linspace(-w - step, w + step, math.ceil(2 * (w + step) / step) + 1)
                         for w in half)
        u, v = np.meshgrid(along, across)
        c, s = math.cos(heading), math.sin(heading)
        offsets = np.column_stack(((c * u - s * v).ravel(), (s * u + c * v).ravel()))
        cells = self.cell((points[:, None, :] + offsets).reshape(-1, 2))
        return bool(self.free[cells].all()), nearest


def directions(edge):
    """edge (a, b) · (a, b, oneway) → 실제 lane 방향 목록. 일방통행은 a → b 하나, 아니면 양방향."""
    a, b = edge[0], edge[1]
    return [(a, b)] if is_oneway(edge) else [(a, b), (b, a)]


def is_oneway(edge):
    return len(edge) > 2 and bool(edge[2])


def parse_link(link):
    """rmf_topology.yaml links 한 줄 → (a, b, oneway). [a, b] = 양방향 · [a, b, oneway] = a → b 만."""
    a, b, *opt = link
    if any(o != 'oneway' for o in opt):
        raise ValueError(f'링크 옵션은 oneway 만: {link}')
    return (a, b, bool(opt))


def reachable(edges, root, reverse=False):
    """root 에서 lane 방향대로 갈 수 있는 곳 (reverse=True 면 root 로 돌아올 수 있는 곳)."""
    arcs = [d[::-1] if reverse else d for e in edges for d in directions(e)]
    seen = {root}
    while True:
        more = seen | {b for a, b in arcs if a in seen}
        if more == seen:
            return seen
        seen = more


def round_trip(edges, root):
    """충전소에서 갔다가 다시 돌아올 수 있는 곳 (일방통행이 섞여도 왕복 가능해야 목적지)."""
    return reachable(edges, root) & reachable(edges, root, reverse=True)


def _segment_hits_rect(a, b, rect):
    """선분 a–b 가 축 정렬 사각형 [x0, y0, x1, y1] 과 만나는지 (Liang–Barsky)."""
    x0, y0, x1, y1 = rect
    xmin, xmax, ymin, ymax = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
    dx, dy = b[0] - a[0], b[1] - a[1]
    lo, hi = 0.0, 1.0
    for p, q in ((-dx, a[0] - xmin), (dx, xmax - a[0]), (-dy, a[1] - ymin), (dy, ymax - a[1])):
        if p == 0:
            if q < 0:
                return False
            continue
        t = q / p
        if p < 0:
            lo = max(lo, t)
        else:
            hi = min(hi, t)
        if lo > hi:
            return False
    return True


def zone_lane_map(zones, positions, edges):
    """구역(locations.yaml zones) → 그 구역에 걸리는 RMF lane index.

    lane index 는 graph() 와 같은 순서: edges 를 차례로 펼친 lane 번호 (양방향 = 2개 · 일방통행 = 1개).
    걸리는 조건: 끝점이 구역 places 에 있음 · 선분이 rect 와 만남.
    걸리는 lane 이 없는 구역은 뺀다 (repair_rmf ZoneLanes 는 빈 목록을 거부한다).
    """
    first, n = [], 0
    for e in edges:
        first.append(n)
        n += len(directions(e))
    lanes, pairs = {}, {}
    for zone, cfg in (zones or {}).items():
        cfg = cfg or {}
        places, rect = set(cfg.get('places') or []), cfg.get('rect')
        hit = [k for k, e in enumerate(edges)
               if {e[0], e[1]} & places or (rect and len(rect) == 4
                                            and _segment_hits_rect(positions[e[0]], positions[e[1]], rect))]
        if hit:
            lanes[zone] = [first[k] + j for k in hit for j in range(len(directions(edges[k])))]
            pairs[zone] = [[edges[k][0], edges[k][1]] for k in hit]
    return lanes, pairs


def generate(common, map_path, nav_path, out, visualize=False, *, robot_ids=None, config=None):
    locs = load(common / 'locations.yaml')['locations']
    from .config import config_dir

    config = config if config is not None else config_dir()
    topology = load(config / 'rmf_topology.yaml')
    policy = load(config / 'rmf_policy.yaml')
    robots = load(common / 'robots.yaml')['robots']
    fleet = load(config / 'rmf_fleet.yaml')
    shape = load(nav_path)['global_costmap']['global_costmap']['ros__parameters']
    footprint = yaml.safe_load(shape['footprint'])
    pad = policy['footprint_padding_m']
    radius = max(math.hypot(*vertex) for vertex in footprint) + pad
    half = tuple(max(abs(vertex[axis]) for vertex in footprint) + pad for axis in (0, 1))
    raster = Raster(map_path)
    positions = {name: (pose['x'], pose['y']) for name, pose in locs.items()}
    if set(positions) & topology['transit'].keys():
        raise ValueError('Transit names collide with public destinations')
    positions.update({name: tuple(xy) for name, xy in topology['transit'].items()})
    temporary, fixed = (set(topology[k]) for k in ('temporary', 'fixed_heading'))
    holds = set(topology['holding_candidates'])
    robot = policy['robot_id']
    charger = robots[robot]['home']
    selected = [robot] if robot_ids is None else list(robot_ids)
    if not selected or len(set(selected)) != len(selected) or not set(selected) <= robots.keys():
        raise ValueError('Fleet robot IDs must be unique entries from Common')
    chargers = {rid: robots[rid]['home'] for rid in selected}
    if (topology['entry'] != charger or not (temporary | fixed) <= locs.keys()
            or not holds <= topology['transit'].keys()):
        raise ValueError('Topology roles or charger do not match Common')
    all_edges, live_edges, details = [], [], []
    for a, b, oneway in map(parse_link, topology['links']):
        docking = fixed & {a, b}
        if len(docking) > 1:
            raise ValueError('A docking lane must have one fixed-heading endpoint')
        heading = locs[next(iter(docking))]['yaw'] if docking else None
        free, clearance = raster.lane(positions[a], positions[b], radius, half, heading)
        if not free:
            raise ValueError(f'{a} → {b} crosses occupied/unknown space or lacks footprint clearance ({clearance:.3f} m)')
        edge = (a, b, oneway)
        all_edges.append(edge)
        if not (temporary | fixed) & {a, b}:
            live_edges.append(edge)
        details.append({'from': a, 'to': b, 'oneway': oneway, 'center_clearance_m': round(clearance, 3),
                        'mode': 'fixed_heading_candidate' if docking else 'circumscribed',
                        'live_lane': edge in live_edges})

    if not locs.keys() <= round_trip(all_edges, charger):
        raise ValueError('A Common destination is missing from the CPU candidate topology '
                         '(일방통행이면 충전소에서 갔다가 돌아올 수 있어야 함)')
    eligible = sorted(locs.keys() & round_trip(live_edges, charger))
    if not set(chargers.values()) <= set(eligible) or len(set(chargers.values())) != len(chargers):
        raise ValueError('Fleet robots require distinct chargers connected to the Live Graph')
    names = list(positions)
    indexes = {name: i for i, name in enumerate(names)}
    def graph(edges):
        linked = round_trip(edges, charger)
        vertices = [[*positions[name], {'name': name,
                    **({'is_charger': True} if name in chargers.values() else {}),
                    **({'is_holding_point': True} if name in holds & linked else {})}]
                    for name in names]
        lanes = [[indexes[a], indexes[b], {}] for edge in edges for a, b in directions(edge)]
        return {'building_name': 'repair_shop', 'doors': {},
                'levels': {topology['level']: {'vertices': vertices, 'lanes': lanes}}}

    fleet_data = fleet['rmf_fleet']
    fleet_data['name'] = policy['fleet_name']
    fleet_data['profile'] = {'footprint': round(radius, 4),
                             'vicinity': round(radius + policy['vicinity_margin_m'], 4)}
    fleet_data['robots'] = {rid: {'charger': home} for rid, home in chargers.items()}
    out.mkdir(parents=True, exist_ok=True)
    for name, data in (('live.graph.yaml', graph(live_edges)), ('fake.graph.yaml', graph(all_edges)),
                       ('fleet.yaml', fleet)):
        (out / name).write_text(yaml.safe_dump(data, sort_keys=False))
    # L3-A: 장비 구역 잠금 → RMF lane closure 매핑 (repair_rmf adapter 의 zone_lanes_file)
    zones = load(common / 'locations.yaml').get('zones') or {}
    zone_report = {}
    for profile, edges in (('live', live_edges), ('fake', all_edges)):
        lanes, pairs = zone_lane_map(zones, positions, edges)
        target = out / f'{profile}.zone_lanes.yaml'
        if lanes:
            target.write_text(yaml.safe_dump(lanes, sort_keys=False))
        elif target.exists():
            target.unlink()
        zone_report[profile] = pairs
    inputs = [map_path, raster.image_path, nav_path, *((config if name.startswith('rmf_') else common) / name for name in
              ('locations.yaml', 'robots.yaml', 'rmf_topology.yaml', 'rmf_policy.yaml', 'rmf_fleet.yaml'))]
    result = {'public_destinations': sorted(locs), 'provisional_wait_park': sorted(temporary),
              'fixed_heading_only': sorted(fixed), 'live_allowlist': eligible, 'robot': robot,
              'circumscribed_radius_m': round(radius, 4),
              'costmap_inflation_radius_m': shape['inflation_layer']['inflation_radius'],
              'adapter': policy['adapter'], 'lanes': details, 'zone_lanes': zone_report,
              'sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}}
    if robot_ids is not None:
        result['robots'] = chargers
    (out / 'manifest.json').write_text(json.dumps(result, indent=2) + '\n')
    if visualize:
        plot(raster, positions, locs, temporary, fixed, all_edges, live_edges, out)
    return result


def plot(raster, points, locs, temporary, fixed, edges, live, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Affine2D

    height, width = raster.pixels.shape
    fig, ax = plt.subplots(figsize=(14, 8), layout='constrained')
    transform = Affine2D().rotate(raster.yaw).translate(raster.x, raster.y) + ax.transData
    ax.imshow(raster.pixels, cmap='gray', extent=(0, width*raster.res, 0, height*raster.res),
              transform=transform)
    for e in edges:
        a, b = e[0], e[1]
        ax.plot(*zip(points[a], points[b]), color='#117966' if e in live else '#cc6600',
                linestyle='-' if e in live else '--', linewidth=1.8)
        if is_oneway(e):                                   # 일방통행 화살표
            ax.annotate('', points[b], points[a], arrowprops={'arrowstyle': '->', 'color': '#0b5a4b', 'lw': 1.4})
    for name in locs:
        color = '#c44800' if name in temporary | fixed else '#064b8d'
        ax.scatter(*points[name], s=22, c=color, zorder=4)
        ax.annotate(name, points[name], fontsize=7, xytext=(3, 6), textcoords='offset points')
    for name in set(points) - locs.keys():
        ax.scatter(*points[name], s=15, c='#117966', marker='s')
        if name.startswith('h_'):
            ax.annotate(name, points[name], fontsize=7, xytext=(4, 5), textcoords='offset points')
    ax.autoscale()
    ax.set(xlabel='map x (m)', ylabel='map y (m)', aspect='equal',
           title='Repair shop L1 lanes and destinations')
    ax.plot([], [], color='#117966', label='Circumscribed footprint clearance')
    ax.plot([], [], '--', color='#cc6600', label='CPU only: temporary or fixed heading')
    ax.legend(loc='lower right')
    fig.savefig(out / 'shop-l1-graph.png', dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('common', 'map', 'nav', 'out'):
        parser.add_argument(f'--{arg}', type=Path, required=True)
    parser.add_argument('--plot', action='store_true')
    parser.add_argument('--robots', nargs='+', help='Fleet robot IDs from Common')
    args = parser.parse_args()
    result = generate(args.common, args.map, args.nav, args.out, args.plot, robot_ids=args.robots)
    print(json.dumps({k: result[k] for k in ('public_destinations', 'live_allowlist')}))


if __name__ == '__main__':
    main()
