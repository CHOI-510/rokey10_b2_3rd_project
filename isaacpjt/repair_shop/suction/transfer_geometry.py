"""Arm-only geometry shared by the #79 trial and the Pocket executor."""
import math

import numpy as np


R_DOWN = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
COMPACT_PUSH_OVER_M = 0.008


def min_jerk(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def contact_detected(progress, actual, command, lag_m):
    return progress > 0.15 and np.linalg.norm(actual - command) > lag_m


def wrist_quarter_turn(q, limits):
    q = np.asarray(q, dtype=float).copy()
    candidates = [q[-1] + sign * math.pi / 2 for sign in (-1, 1)]
    candidates = [v for v in candidates if limits[-1, 0] <= v <= limits[-1, 1]]
    if not candidates:
        return None
    q[-1] = min(candidates, key=abs)
    return q


def tray_swing(q, limits, base, tcp, tray):
    q = np.asarray(q, dtype=float).copy()
    a0 = math.atan2(tcp[1] - base[1], tcp[0] - base[0])
    a1 = math.atan2(tray[1] - base[1], tray[0] - base[0])
    delta = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    candidates = [q[0] + delta + 2 * math.pi * k for k in (-1, 0, 1)]
    candidates = [v for v in candidates if limits[0, 0] <= v <= limits[0, 1]]
    if not candidates:
        return None
    positive = [v for v in candidates if 0 < v - q[0] <= math.pi + math.radians(15)]
    valid = positive if positive and abs(abs(delta) - math.pi) < math.radians(15) else candidates
    q[0] = min(valid, key=lambda v: abs(v - q[0]))
    return q


def arc_parameters(base, start, goal_yaw, radius, height):
    angle = math.atan2(start[1] - base[1], start[0] - base[0])
    delta = (goal_yaw - angle + math.pi) % (2 * math.pi) - math.pi
    r0 = float(np.linalg.norm(start[:2] - base[:2]))
    length = max(0.1, abs(delta) * (r0 + radius) / 2 + abs(radius - r0))
    return angle, delta, r0, radius, height, length


def arc_point(base, start, parameters, progress):
    angle, delta, r0, r1, height, _ = parameters
    th = angle + progress * delta
    r = r0 + progress * (r1 - r0)
    return np.array([base[0] + r * math.cos(th), base[1] + r * math.sin(th),
                     start[2] + progress * (height - start[2])])


def pocket_entry_y(kind, center_y, box_width, tray_y_max):
    return min(tray_y_max - box_width / 2 - 0.004, center_y + (0.030 if kind == 'S' else 0.0))


def compaction_push_y(source_y, target_y):
    return min(target_y, source_y) - COMPACT_PUSH_OVER_M


def camera_tcp_target(tcp, tcp_rotation, camera, camera_rotation, aim, aim_rotation):
    relative_pos = tcp_rotation.T @ (camera - tcp)
    relative_rotation = tcp_rotation.T @ camera_rotation
    tool_rotation = aim_rotation @ relative_rotation.T
    return aim - tool_rotation @ relative_pos, tool_rotation


def shelf_clearance(tcp, box_top_z):
    """Raise in place before the #79 pre-top approach."""
    target = np.asarray(tcp, dtype=float).copy()
    target[2] = max(target[2], box_top_z + 0.15)
    return target


def pocket_approach(kind, center_y, box_width, tray_y_max, occupied):
    """#79 pocket approach points as (stage, tray Y, height above the box)."""
    if occupied:
        entry_y = pocket_entry_y(kind, center_y, box_width, tray_y_max)
        yield 'over_slot', entry_y, 0.35
        if abs(entry_y - center_y) > 0.005:
            yield 'tray_hover', entry_y, 0.12
            yield 'tray_slide', center_y, 0.12
            return
    yield 'tray_hover', center_y, 0.15
