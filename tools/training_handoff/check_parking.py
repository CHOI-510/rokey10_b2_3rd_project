#!/usr/bin/env python3
"""Read-only comparison of PR #116 candidates against V2 maps and optional USD scenes."""

import argparse
import csv
from contextlib import redirect_stdout
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'repair_common/config'
MAPS = ROOT / 'robotics/repair_navigation/maps'


def load(path):
    return yaml.safe_load(path.read_text())


def polygon(location, footprint):
    x, y, yaw = (location[key] for key in ('x', 'y', 'yaw'))
    c, s = math.cos(yaw), math.sin(yaw)
    return footprint @ np.array([[c, s], [-s, c]]) + [x, y]


class Grid:
    def __init__(self, filename):
        config = load(filename)
        self.resolution = config['resolution']
        self.origin = np.array(config['origin'][:2])
        self.yaw = config['origin'][2]
        with Image.open(filename.parent / config['image']) as image:
            self.pixels = np.array(image.convert('L'))[::-1]
        values = self.pixels / 255
        occupancy = values if config['negate'] else 1 - values
        self.occupied = occupancy > config['occupied_thresh']
        self.unknown = ~self.occupied & (occupancy >= config['free_thresh'])
        self.details = dict(config, image_shape=list(self.pixels.shape))

    def intersection(self, shape):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        points = (shape - self.origin) @ np.array([[c, -s], [s, c]]) / self.resolution
        minimum, maximum = np.floor(points.min(0)).astype(int), np.floor(points.max(0)).astype(int)
        height, width = self.pixels.shape
        outside = bool((points.min(0) < 0).any() or (points.max(0) >= [width, height]).any())
        xs, ys = np.meshgrid(np.arange(max(0, minimum[0]), min(width, maximum[0] + 1)),
                             np.arange(max(0, minimum[1]), min(height, maximum[1] + 1)))
        # Convex footprint vs each grid square. X/Y overlap is covered by the search box.
        edges = np.roll(points, -1, axis=0) - points
        axes = np.column_stack((edges[:, 1], -edges[:, 0]))
        hull = points @ axes.T
        centers = np.stack((xs + 0.5, ys + 0.5), axis=-1) @ axes.T
        radius = np.abs(axes).sum(axis=1) * 0.5
        hits = ((centers + radius >= hull.min(0)) & (centers - radius <= hull.max(0))).all(axis=-1)
        return {
            'occupied': int(self.occupied[ys[hits], xs[hits]].sum()),
            'unknown': int(self.unknown[ys[hits], xs[hits]].sum()),
            'outside': outside,
        }


def category(name):
    for prefix, label in (
        ('charge_', 'charging'), ('tool_rack', 'toolbox_rack'), ('retail_', 'retail'),
        ('stock', 'warehouse'), ('coop_stage', 'bumper_pickup'), ('bumper_rack', 'bumper_receiving'),
        ('lift_', 'workplace'), ('waste', 'waste'), ('refuge_', 'refuge'),
    ):
        if name.startswith(prefix):
            return label
    return 'other'


def load_scene_comparison(measurement, runtime):
    sys.path.insert(0, str(ROOT / 'tools/layout'))
    import scene_map
    from check_shop import nearest
    from pxr import Usd, UsdGeom, UsdUtils

    sim = load(ROOT / 'isaacpjt/repair_shop/sim_config.yaml')
    assets = load(CONFIG / 'assets.yaml')
    entry = assets['scene_assets'][sim['env_asset']]
    operating = ROOT / assets['root'] / entry['file']
    paths = {'operating': operating}
    if measurement:
        paths['measurement'] = measurement
    metadata, stages = {}, {}
    for key, path in paths.items():
        if not path.is_file():
            raise ValueError(f'{key} USD missing: {path}')
        stage = Usd.Stage.Open(str(path))
        if not stage:
            raise ValueError(f'Unable to open {path}')
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        bounds = {}
        for prim in stage.GetPrimAtPath('/World').GetChildren():
            name = prim.GetName()
            if name.startswith('robot') or not prim.IsA(UsdGeom.Imageable):
                continue
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not box.IsEmpty():
                bounds[name] = [list(box.GetMin()), list(box.GetMax())]
        _, _, missing = UsdUtils.ComputeAllDependencies(str(path))
        with path.open('rb') as stream:
            digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        metadata[key] = {
            'path': str(path), 'sha256': digest, 'meters_per_unit': UsdGeom.GetStageMetersPerUnit(stage),
            'up_axis': str(UsdGeom.GetStageUpAxis(stage)), 'unresolved_dependencies': sorted(map(str, missing)),
            'anchors': {name: bounds.get(name) for name in ('Floor', 'ExteriorApron')},
        }
        if key == 'operating':
            metadata[key]['catalog_sha256_matches'] = digest == entry['sha256']
        stages[key] = (stage, bounds)

    if measurement:
        old, new = stages['measurement'][1], stages['operating'][1]
        metadata['authored_bounds_delta'] = {
            name: {'measurement': old.get(name), 'operating': new.get(name)}
            for name in sorted(old.keys() | new.keys())
            if name not in old or name not in new or not np.allclose(old[name], new[name], atol=0.005, rtol=0)
        }
    if metadata['operating']['meters_per_unit'] != 1.0 or metadata['operating']['up_axis'] != 'Z':
        raise ValueError('Geometry check requires a metre-based Z-up operating scene')
    with redirect_stdout(sys.stderr):
        stage = scene_map.load_stage(operating) if runtime else stages['operating'][0]
    solid = [(name, np.array(poly)) for name, poly in
             scene_map.footprints(scene_map.triangles(stage), scene_map.BANDS['shop_collision'])
             if len(poly) > 2 and '/Floor' not in name and '/ExteriorApron' not in name]
    if not solid:
        raise ValueError('No operating collision geometry resolved')
    metadata['runtime_fixtures'] = runtime
    metadata['projected_polygons'] = len(solid)
    return metadata, lambda points: nearest(points, solid)



def screen_cooperative_pair(footprint, grids, nearest):
    """Calculate paired staging hypotheses for the runtime's nominal docking poses."""
    sys.path.insert(0, str(ROOT / 'isaacpjt/repair_shop/coop'))
    from dual_grasp_planner import compute_adaptive_flank_goals

    config = load(ROOT / 'isaacpjt/repair_shop/sim_config.yaml')['unified_env']['bumper_transport']
    stand = config['pickup_stand']
    zones = load(CONFIG / 'locations.yaml')['zones']
    rect = zones['bumper_route_west']['rect']
    defaults = config.get('control', {})
    half_flank = defaults.get('gather_half_flank_m', 1.24)
    goals = np.array(compute_adaptive_flank_goals(
        stand['xy'], math.radians(stand['station_yaw_deg'] - 180), half_flank_m=half_flank, setback_m=0.62))
    heading = np.array([math.cos(goals[0, 2]), math.sin(goals[0, 2])])
    angles = np.arange(24) * 2 * np.pi / 24
    radius = np.linalg.norm(footprint, axis=1).max() / math.cos(np.pi / 24)
    turning_hull = radius * np.column_stack((np.cos(angles), np.sin(angles)))

    def screen(shape):
        return {
            'map_conflict': any(any(grid.intersection(shape).values()) for grid in grids.values()),
            'inside_reserved_rect': bool((shape >= rect[:2]).all() and (shape <= rect[2:]).all()),
            'usd_gap_m': nearest(shape)[0],
        }

    docking = [screen(polygon(dict(zip(('x', 'y', 'yaw'), pose)), footprint)) for pose in goals]
    rows = []
    for setback in (0.35, 0.55, 0.75, 1.0, 1.3):
        staging = goals[:, :2] - setback * heading
        results = [screen(turning_hull + point) for point in staging]
        # Footprint polygons are translated without rotation between staging and docking.
        # Their convex swept polygon is the convex hull of endpoint corners.
        from scene_map import hull2d
        swept = []
        for idx in range(2):
            pose = dict(zip(('x', 'y', 'yaw'), goals[idx]))
            end = polygon(pose, footprint)
            hull = np.array(hull2d(np.vstack((end, end - setback * heading))))
            swept.append(screen(hull))
        def clear(s):
            return (not s['map_conflict'] and s['inside_reserved_rect'] and s['usd_gap_m'] >= 0.05)
        rows.append({
            'setback_from_nominal_docking_m': setback,
            'leader_pose': [*staging[0].tolist(), float(goals[0, 2])],
            'follower_pose': [*staging[1].tolist(), float(goals[1, 2])],
            'turning_at_staging': results, 'straight_docking_sweep': swept,
            'staging_clear': all(map(clear, results)), 'full_screen_clear': all(map(clear, results + swept)),
        })
    return {'reservation_rect': rect, 'nominal_dock_poses': goals.tolist(),
            'pair_center_spacing_m': half_flank * 2, 'nominal_docking': docking,
            'candidates': rows, 'physical_arm_ik_and_loaded_sweep': 'NOT TESTED'}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', type=Path, help='Write per-location results as CSV')
    parser.add_argument('--usd', action='store_true', help='Check operating collision geometry with OpenUSD')
    parser.add_argument('--measurement-usd', type=Path, help='Compose this #116 source USD for frame/bounds comparison')
    parser.add_argument('--authored-only', action='store_true', help='Exclude V2 runtime fixture composition')
    parser.add_argument('--coop-pair', action='store_true', help='Screen coupled bumper staging hypotheses; requires --usd')
    args = parser.parse_args()
    if args.coop_pair and not (args.usd or args.measurement_usd):
        parser.error('--coop-pair requires USD geometry')

    candidates = load(CONFIG / 'candidates/parking_pr116.yaml')
    current = load(CONFIG / 'locations.yaml')['locations']
    footprint = np.array(load(CONFIG / 'safety/navigation.yaml')['footprint_m'], dtype=float)
    grids = {name: Grid(MAPS / f'{name}.yaml') for name in ('shop', 'shop_collision')}
    usd_meta, nearest = (load_scene_comparison(args.measurement_usd, not args.authored_only)
                         if args.usd or args.measurement_usd else (None, None))
    rows = []
    for name, location in candidates['locations'].items():
        baseline = current.get(name)
        row = {'location': name, 'category': category(name), **location}
        if baseline:
            dx, dy, da = (location[key] - baseline[key] for key in ('x', 'y', 'yaw'))
            row.update(current_x=baseline['x'], current_y=baseline['y'], current_yaw=baseline['yaw'],
                       delta_x_m=dx, delta_y_m=dy, delta_xy_m=math.hypot(dx, dy),
                       delta_yaw_deg=math.degrees(math.atan2(math.sin(da), math.cos(da))))
        for key, pose in [('candidate', location), ('current', baseline)]:
            if pose is None:
                continue
            shape = polygon(pose, footprint)
            for layer, grid in grids.items():
                row.update({f'{key}_{layer}_{metric}': value
                            for metric, value in grid.intersection(shape).items()})
            if nearest:
                gap, prim = nearest(shape)
                row.update({f'{key}_usd_gap_m': gap, f'{key}_usd_nearest': prim})
        layers = [row[f'candidate_{grid}_{field}'] for grid in grids
                  for field in ('occupied', 'unknown', 'outside')]
        interference = any(layers) or row.get('candidate_usd_gap_m', math.inf) < 0
        row['static_screen'] = 'HOLD' if interference else 'CLEAR_IN_SCREEN'
        rows.append(row)

    if args.csv:
        fields = list(dict.fromkeys(key for row in rows for key in row))
        with args.csv.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fields)
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps({
        'candidate_source': candidates['source_commit'],
        'measurement_scene_commit': candidates['measurement_scene_commit'],
        'footprint_m': footprint.tolist(), 'maps': {name: grid.details for name, grid in grids.items()},
        'usd': usd_meta, 'locations': rows,
        'cooperative_pair': screen_cooperative_pair(footprint, grids, nearest) if args.coop_pair else None,
    }, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
