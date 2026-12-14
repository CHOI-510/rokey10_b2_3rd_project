#!/usr/bin/env python3
"""Offline geometry and kinematic-follow check for configured Sonata routes."""
import argparse
import json
import math
import sys
import types

import yaml
from pxr import Usd, UsdGeom, UsdPhysics


def _stub_ros_imports():
    rclpy = types.ModuleType('rclpy')
    rclpy.ok = lambda: False
    rclpy.init = lambda: None
    msg = types.ModuleType('std_msgs.msg')
    msg.String = type('String', (), {})
    std_msgs = types.ModuleType('std_msgs')
    std_msgs.msg = msg
    sys.modules.setdefault('rclpy', rclpy)
    sys.modules.setdefault('std_msgs', std_msgs)
    sys.modules.setdefault('std_msgs.msg', msg)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _simulate(points, yaw, gear, cfg, start=None):
    """Kinematic bicycle approximation using VehicleMotion's pure-pursuit settings."""
    from equipment_link import VehicleMotion

    controller = VehicleMotion(cfg)
    controller._smooth_points(points, gear, 0.0)
    controller._activate_phase()
    pos = tuple(start or points[0])
    speed, t, dt = 0.0, 0.0, 1.0 / 120.0
    max_curvature = math.tan(controller.max_steer) / controller.wheelbase
    for _ in range(180 * 120):
        goal = points[-1]
        dist = math.hypot(goal[0] - pos[0], goal[1] - pos[1])
        if dist <= controller.stop_tolerance and speed <= 0.06:
            return {'ok': True, 'seconds': t, 'xy': list(pos), 'yaw_rad': yaw,
                    'yaw_deg': math.degrees(yaw),
                    'goal_error_m': dist}
        target = controller._target_point(pos)
        travel_yaw = yaw if gear > 0 else _wrap(yaw + math.pi)
        bearing = math.atan2(target[1] - pos[1], target[0] - pos[0])
        alpha = _wrap(bearing - travel_yaw)
        look = max(controller.lookahead, math.hypot(target[0] - pos[0], target[1] - pos[1]))
        curvature = max(-max_curvature, min(max_curvature, 2.0 * math.sin(alpha) / look))
        steering = math.atan(controller.wheelbase * curvature) * gear
        yaw_rate = gear * speed / controller.wheelbase * math.tan(steering)
        remain = max(0.0, controller.cumulative[-1] - controller.progress_s)
        desired = min(controller.max_speed, math.sqrt(2.0 * controller.deceleration * remain))
        delta = (controller.acceleration if desired > speed else controller.deceleration) * dt
        speed += math.copysign(min(abs(desired - speed), delta), desired - speed)
        pos = (pos[0] + gear * speed * math.cos(yaw) * dt,
               pos[1] + gear * speed * math.sin(yaw) * dt)
        yaw = _wrap(yaw + yaw_rate * dt)
        t += dt
    return {'ok': False, 'seconds': t, 'xy': list(pos), 'yaw_rad': yaw,
            'yaw_deg': math.degrees(yaw),
            'goal_error_m': math.hypot(points[-1][0] - pos[0], points[-1][1] - pos[1])}


def _car_extents(asset):
    stage = Usd.Stage.Open(asset)
    if not stage or not stage.GetDefaultPrim():
        raise RuntimeError(f'could not open Sonata asset: {asset}')
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']) \
        .ComputeWorldBound(stage.GetDefaultPrim()).ComputeAlignedRange()
    return tuple(float(v) for v in r.GetSize())


def _swept_overlaps(stage, routes, car_length, car_width):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    obstacles = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or not prim.IsActive():
            continue
        if path in ('/World/Floor', '/World/ExteriorApron') or path.startswith(
                ('/World/Station1/', '/World/Station2/', '/World/Car1', '/World/Car2')):
            continue  # station placeholders are disabled when the lifts are referenced
        try:
            b = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            lo, hi = b.GetMin(), b.GetMax()
            if lo[2] <= 1.5 and hi[2] >= 0.0 and hi[0] - lo[0] < 15 and hi[1] - lo[1] < 15:
                obstacles.append((path, float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1])))
        except Exception:
            continue
    hits = []
    for name, points in routes.items():
        for i, (x, y) in enumerate(points):
            a = points[max(0, i - 1)]
            b = points[min(len(points) - 1, i + 1)]
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            ex = abs(math.cos(yaw)) * car_length / 2 + abs(math.sin(yaw)) * car_width / 2
            ey = abs(math.sin(yaw)) * car_length / 2 + abs(math.cos(yaw)) * car_width / 2
            for path, xmin, ymin, xmax, ymax in obstacles:
                if x + ex > xmin and x - ex < xmax and y + ey > ymin and y - ey < ymax:
                    hits.append({'route': name, 'point': i, 'collider': path})
    return hits


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default='isaacpjt/repair_shop/sim_config.yaml')
    parser.add_argument('--stage', default='isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd')
    args = parser.parse_args()
    _stub_ros_imports()
    sys.path.insert(0, 'isaacpjt/repair_shop')
    from equipment_link import VehicleMotion

    with open(args.config, encoding='utf-8') as f:
        sim_cfg = yaml.safe_load(f)
    vehicle_cfg = sim_cfg['equipment']['car_1']
    stage = Usd.Stage.Open(args.stage)
    result = {'stage': args.stage, 'routes': {}, 'simulated': {}, 'collisions': []}
    vehicle = VehicleMotion(vehicle_cfg)
    vehicle.stage = stage
    extent = _car_extents(vehicle.asset_path)
    result['sonata_size_m'] = extent
    for lift in ('lift_1', 'lift_2'):
        entry, exit_path = vehicle._lift_points(lift)
        exit_reverse = vehicle.exit_reverse_path
        cfg = vehicle.route_cfg[lift]
        route = {
            'entry': entry,
            'exit_reverse': exit_reverse,
        }
        if exit_reverse != list(reversed(entry)):
            raise AssertionError(f'{lift} exit route must retrace the entry waypoints in reverse')
        result['routes'][lift] = {name: {'waypoints': len(points), 'length_m': _length(points),
                                         'start': points[0], 'end': points[-1]}
                                  for name, points in route.items()}
        turn = vehicle._prim_xy(f"{vehicle.route_root}/{cfg['turn']}")
        pre = vehicle._prim_xy(f"{vehicle.route_root}/{cfg['prelift']}")
        turn_radius = math.hypot(turn[0] - pre[0], turn[1] - pre[1])
        min_radius = vehicle.wheelbase / math.tan(vehicle.max_steer)
        if turn_radius + 1e-4 < min_radius:
            raise AssertionError(f'{lift} turn radius {turn_radius:.3f} < bicycle minimum {min_radius:.3f} m')
        if math.hypot(entry[-1][0] - (vehicle.goal_xy[0]), entry[-1][1] - vehicle.goal_xy[1]) > 1e-6:
            raise AssertionError(f'{lift} entry does not end at dock')
        for key, points, yaw, gear in (
            ('entry', entry, math.pi, 1),
            ('exit_reverse', exit_reverse, math.pi / 2, -1),
        ):
            outcome = _simulate(points, yaw, gear, vehicle_cfg)
            result['simulated'][f'{lift}_{key}'] = outcome
            if not outcome['ok']:
                raise AssertionError(f'{lift} {key} pure-pursuit route did not settle: {outcome}')
        reverse = result['simulated'][f'{lift}_exit_reverse']
        if abs(_wrap(reverse['yaw_rad'] - math.pi)) > 0.20:
            raise AssertionError(f'{lift} reverse route should finish facing the entry direction: {reverse}')
    result['collisions'] = _swept_overlaps(stage,
        {f'{lift}_{name}': points for lift in ('lift_1', 'lift_2')
         for name, points in [('entry', vehicle._lift_points(lift)[0]),
                              ('exit', vehicle._lift_points(lift)[1])]},
        extent[0], extent[1])
    print(json.dumps(result, indent=2))
    if result['collisions']:
        raise SystemExit(f"swept AABB overlaps {len(result['collisions'])} environment colliders")


if __name__ == '__main__':
    main()
