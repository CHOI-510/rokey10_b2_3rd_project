#!/usr/bin/env python3
"""Static USD AABB checks for two robot spawns, environment, and lift zones."""
import json
import sys

from pxr import Usd, UsdGeom, UsdPhysics

sys.path.insert(0, 'isaacpjt/repair_shop')
from lift_setup import spawn_lift

path = 'isaacpjt/assets/environment/repair_shop/environment_setting_robot1_nav_05_spawn.usda'
stage = Usd.Stage.Open(path)
assert stage, path
for eid, config in (
    ('lift_1', {'station': '/World/Station1', 'car': True, 'car_placeholder': '/World/Car1'}),
    ('lift_2', {'station': '/World/Station2', 'car_placeholder': '/World/Car2'}),
):
    spawn_lift(stage, eid, config)

cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])


def bounds(prim):
    value = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return [[float(value.GetMin()[i]), float(value.GetMax()[i])] for i in range(3)]


def overlap(a, b, threshold=0.01):
    return [min(a[i][1], b[i][1]) - max(a[i][0], b[i][0]) for i in range(3)]


robot_bounds = {name: bounds(stage.GetPrimAtPath(f'/World/{name}'))
                for name in ('robot1', 'robot2')}
external_colliders = []
for prim in Usd.PrimRange(stage.GetPseudoRoot()):
    if not prim.HasAPI(UsdPhysics.CollisionAPI) or not prim.IsA(UsdGeom.Gprim):
        continue
    if any(prim.GetPath().HasPrefix(f'/World/{name}')
           for name in ('robot1', 'robot2', 'Robot1ROS2', 'Robot2ROS2')):
        continue
    external_colliders.append((str(prim.GetPath()), bounds(prim)))

report = {'stage': path, 'robots': robot_bounds, 'robot_pair_overlap_m': overlap(
    robot_bounds['robot1'], robot_bounds['robot2']), 'external_aabb_overlaps': {}}
for name, robot_box in robot_bounds.items():
    hits = []
    for collider_path, collider_box in external_colliders:
        if collider_path == '/World/Floor':
            continue
        depth = overlap(robot_box, collider_box)
        if all(value > 0.01 for value in depth):
            hits.append({'prim': collider_path, 'overlap_m': depth})
    report['external_aabb_overlaps'][name] = hits

for eid in ('lift_1', 'lift_2'):
    robot_hit = overlap(robot_bounds['robot1'], bounds(stage.GetPrimAtPath(f'/World/Equipment/{eid}/Lift')))
    robot2_hit = overlap(robot_bounds['robot2'], bounds(stage.GetPrimAtPath(f'/World/Equipment/{eid}/Lift')))
    if eid == 'lift_1':
        car_hit = overlap(bounds(stage.GetPrimAtPath('/World/Equipment/lift_1/Car')),
                          bounds(stage.GetPrimAtPath('/World/Equipment/lift_2/Lift')))
        report['car_lift2_overlap_m'] = car_hit
    report.setdefault('robot_lift_overlap_m', {})[eid] = {
        'robot1': robot_hit, 'robot2': robot2_hit}

assert not all(value > 0.01 for value in report['robot_pair_overlap_m'])
assert not any(report['external_aabb_overlaps'].values())
assert all(not all(value > 0.01 for value in pair[robot])
           for pair in report['robot_lift_overlap_m'].values()
           for robot in ('robot1', 'robot2'))
assert not all(value > 0.01 for value in report['car_lift2_overlap_m'])
print(json.dumps(report, indent=2))
