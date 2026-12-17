"""Apply a checked Nav2 profile without changing the baseline configuration file."""

import json
import math


def apply_footprint(params, document):
    footprint = json.dumps(document['footprint_m'])
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['footprint'] = footprint


def apply_profile(params, document, name):
    spec = document['profiles'][name]
    apply_footprint(params, document)
    local = params['local_costmap']['local_costmap']['ros__parameters']
    global_map = params['global_costmap']['global_costmap']['ros__parameters']
    if not spec:
        return
    local['width'] = local['height'] = spec['local_window_m']
    for costmap in (local, global_map):
        costmap['inflation_layer']['inflation_radius'] = spec['inflation_radius_m']
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    speed, reverse = spec['max_velocity'], spec['min_velocity']
    accel, decel = spec['max_accel'], spec['max_decel']
    horizon = spec['prediction_steps'] * mppi['model_dt']
    half_window = spec['local_window_m'] / 2
    footprint_radius = max(math.hypot(*point) for point in document['footprint_m'])
    required = math.hypot(*speed[:2]) * horizon + footprint_radius
    scan = local['obstacle_layer']['scan']
    if required > half_window or half_window > scan['obstacle_max_range']:
        raise ValueError('MPPI horizon, local costmap, and obstacle marking range disagree')
    mppi.update(time_steps=spec['prediction_steps'], prune_distance=spec['path_prune_m'],
                vx_max=speed[0], vx_min=reverse[0], vy_max=speed[1], wz_max=speed[2],
                ax_max=accel[0], ax_min=decel[0], ay_max=accel[1], ay_min=decel[1], az_max=accel[2])
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=speed, min_velocity=reverse, max_accel=accel, max_decel=decel)
    monitor = params['collision_monitor']['ros__parameters']
    if not (monitor['Stop']['enabled'] and monitor['scan']['enabled'] and monitor['source_timeout'] > 0):
        raise ValueError('anticipatory profile requires laser stop and sensor timeout')
    monitor['Stop']['points'] = json.dumps(spec['stop_polygon_m'])
