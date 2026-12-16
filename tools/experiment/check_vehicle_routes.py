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


def _minimum_curve_radius(points):
    radii = []
    for a, b, c in zip(points, points[1:], points[2:]):
        ab, bc, ac = math.dist(a, b), math.dist(b, c), math.dist(a, c)
        cross = abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]))
        if ab * bc * ac > 1e-8 and cross > 1e-7:
            radii.append(ab * bc * ac / (2.0 * cross))
    return min(radii, default=math.inf)


def _obb_overlaps_aabb(x, y, yaw, length, width, bounds, margin=0.25):
    """SAT check of the rotated car footprint against an inflated collider box."""
    x0, y0, x1, y1 = bounds
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    hx, hy = (x1 - x0) / 2 + margin, (y1 - y0) / 2 + margin
    ux, uy = (math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))
    dx, dy = cx - x, cy - y
    for ax, ay in ((1.0, 0.0), (0.0, 1.0), ux, uy):
        distance = abs(dx * ax + dy * ay)
        car_radius = (length / 2 * abs(ux[0] * ax + ux[1] * ay)
                      + width / 2 * abs(uy[0] * ax + uy[1] * ay))
        box_radius = hx * abs(ax) + hy * abs(ay)
        if distance > car_radius + box_radius:
            return False
    return True


def _lift_pillar_clearance(stage, routes, car_length, car_width, margin=0.25):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    hits = []
    for route_name, points in routes.items():
        station = 'Station1' if 'lift_1' in route_name else 'Station2'
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if not path.startswith(f'/World/{station}/') or not path.endswith(('LiftPost0', 'LiftPost1')):
                continue
            bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            lo, hi = bounds.GetMin(), bounds.GetMax()
            rect = (float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]))
            for i, (x, y) in enumerate(points):
                before, after = points[max(0, i - 1)], points[min(len(points) - 1, i + 1)]
                yaw = math.atan2(after[1] - before[1], after[0] - before[0])
                if _obb_overlaps_aabb(x, y, yaw, car_length, car_width, rect, margin):
                    hits.append({'route': route_name, 'point': i, 'pillar': path})
    return hits


def _simulate(points, yaw, gear, cfg, target_yaw, start=None,
              active_max_speed=None, turn_speed_window=None):
    """Kinematic bicycle approximation using VehicleMotion's pure-pursuit settings."""
    from equipment_link import VehicleMotion

    controller = VehicleMotion(cfg)
    controller.operation = 'enter' if gear < 0 else 'exit'
    controller.active_max_speed = active_max_speed or controller.max_speed
    controller._smooth_points(points, gear, 0.0)
    controller._activate_phase()
    pos = tuple(start or points[0])
    speed, t, dt = 0.0, 0.0, 1.0 / 120.0
    max_curvature = math.tan(controller.max_steer) / controller.wheelbase
    for _ in range(180 * 120):
        goal = points[-1]
        dist = math.hypot(goal[0] - pos[0], goal[1] - pos[1])
        if dist <= controller.stop_tolerance and speed <= 0.06:
            yaw_error = abs(_wrap(yaw - target_yaw))
            return {'ok': yaw_error <= 0.10, 'seconds': t, 'xy': list(pos), 'yaw_rad': yaw,
                    'yaw_deg': math.degrees(yaw), 'yaw_error_deg': math.degrees(yaw_error),
                    'goal_error_m': dist}
        remaining = max(0.0, controller.cumulative[-1] - controller.progress_s)
        fraction = min(1.0, remaining / controller.terminal_approach_distance)
        lookahead = min(controller.lookahead,
                        controller.terminal_lookahead_min +
                        (controller.lookahead - controller.terminal_lookahead_min) * fraction)
        target = controller._target_point(pos, lookahead)
        travel_yaw = yaw if gear > 0 else _wrap(yaw + math.pi)
        bearing = math.atan2(target[1] - pos[1], target[0] - pos[0])
        alpha = _wrap(bearing - travel_yaw)
        look = max(lookahead, math.hypot(target[0] - pos[0], target[1] - pos[1]))
        curvature = max(-max_curvature, min(max_curvature, 2.0 * math.sin(alpha) / look))
        steering = math.atan(controller.wheelbase * curvature) * gear
        yaw_rate = gear * speed / controller.wheelbase * math.tan(steering)
        remain = max(0.0, controller.cumulative[-1] - controller.progress_s)
        desired = min(controller.active_max_speed, math.sqrt(2.0 * controller.deceleration * remain))
        if (turn_speed_window is not None
                and turn_speed_window[0] <= controller.progress_s <= turn_speed_window[1]):
            desired = min(desired, controller.turn_speed)
        if controller.operation == 'enter' and remain <= controller.terminal_approach_distance:
            desired = min(desired, controller.terminal_approach_speed)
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
            for path, xmin, ymin, xmax, ymax in obstacles:
                if _obb_overlaps_aabb(x, y, yaw, car_length, car_width,
                                      (xmin, ymin, xmax, ymax), margin=0.0):
                    hits.append({'route': name, 'point': i, 'collider': path})
    return hits


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default='isaacpjt/repair_shop/sim_config.yaml')
    parser.add_argument('--stage', default='isaacpjt/assets/environment/repair_shop/environment_setting_robot1_nav_05.usd')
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
        exit_forward = vehicle.exit_forward_path
        cfg = vehicle.route_cfg[lift]
        route = {
            'entry': entry,
            'exit_forward': exit_forward,
        }
        if exit_forward[:len(entry)] != list(reversed(entry)):
            raise AssertionError(f'{lift} exit route must retrace entry waypoints in forward gear')
        result['routes'][lift] = {name: {'waypoints': len(points), 'length_m': _length(points),
                                         'start': points[0], 'end': points[-1]}
                                  for name, points in route.items()}
        turn = vehicle._prim_xy(f"{vehicle.route_root}/{cfg['turn']}")
        pre = vehicle._prim_xy(f"{vehicle.route_root}/{cfg['prelift']}")
        pre = (pre[0] + float(cfg.get('path_center_offset_x_m', 0.0)), pre[1])
        turn_radius = _minimum_curve_radius(entry)
        min_radius = vehicle.wheelbase / math.tan(vehicle.max_steer)
        if turn_radius + 1e-4 < min_radius:
            raise AssertionError(f'{lift} turn radius {turn_radius:.3f} < bicycle minimum {min_radius:.3f} m')
        result['routes'].setdefault(lift, {})['minimum_curve_radius_m'] = turn_radius
        if math.hypot(entry[-1][0] - (vehicle.goal_xy[0]), entry[-1][1] - vehicle.goal_xy[1]) > 1e-6:
            raise AssertionError(f'{lift} entry does not end at dock')
        entry_s = [0.0]
        for a, b in zip(entry, entry[1:]):
            entry_s.append(entry_s[-1] + math.dist(a, b))
        turn_index = min(range(len(entry)), key=lambda i: math.dist(entry[i], turn))
        prelift_index = min(range(len(entry)), key=lambda i: math.dist(entry[i], pre))
        turn_s, prelift_s = entry_s[turn_index], entry_s[prelift_index]
        entry_turn_window = (max(0.0, turn_s - vehicle.turn_approach_distance),
                             min(entry_s[-1], prelift_s + vehicle.turn_exit_distance))
        exit_turn_window = (0.0, min(_length(exit_forward),
                                     entry_s[-1] - turn_s + vehicle.turn_exit_distance))
        lift_speed = float(cfg.get('max_speed_mps', vehicle.max_speed))
        for key, points, yaw, gear in (
            ('entry', entry, 0.0, -1),
            ('exit_forward', exit_forward, -math.pi / 2, 1),
        ):
            target_yaw = -math.pi / 2 if key == 'entry' else 0.0
            turn_window = entry_turn_window if key == 'entry' else exit_turn_window
            outcome = _simulate(points, yaw, gear, vehicle_cfg, target_yaw,
                                active_max_speed=lift_speed, turn_speed_window=turn_window)
            result['simulated'][f'{lift}_{key}'] = outcome
            if not outcome['ok']:
                raise AssertionError(f'{lift} {key} pure-pursuit route did not settle: {outcome}')
        exit_result = result['simulated'][f'{lift}_exit_forward']
        if abs(_wrap(exit_result['yaw_rad'])) > 0.20:
            raise AssertionError(f'{lift} forward exit should finish facing +X: {exit_result}')
    result['collisions'] = _swept_overlaps(stage,
        {f'{lift}_{name}': points for lift in ('lift_1', 'lift_2')
         for name, points in [('entry', vehicle._lift_points(lift)[0]),
                              ('exit', vehicle._lift_points(lift)[1])]},
        extent[0], extent[1])
    result['pillar_clearance_margin_m'] = 0.25
    result['pillar_overlaps'] = _lift_pillar_clearance(
        stage,
        {f'{lift}_{name}': points for lift in ('lift_1', 'lift_2')
         for name, points in [('entry', vehicle._lift_points(lift)[0]),
                              ('exit', vehicle._lift_points(lift)[1])]},
        extent[0], extent[1])
    print(json.dumps(result, indent=2))
    if result['collisions']:
        raise SystemExit(f"swept AABB overlaps {len(result['collisions'])} environment colliders")
    if result['pillar_overlaps']:
        raise SystemExit(f"vehicle footprint is within {result['pillar_clearance_margin_m']} m of {len(result['pillar_overlaps'])} lift pillar samples")


if __name__ == '__main__':
    main()
