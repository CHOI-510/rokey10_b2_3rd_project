"""Detect occupied tray locations from calibrated depth, without simulator labels."""
from __future__ import annotations
import numpy as np
if __package__:
    from .cv_box_geometry import detect_horizontal_box
    from .multi_box_plan import BOX, TRAY_X, TRAY_Y
else:
    from cv_box_geometry import detect_horizontal_box
    from multi_box_plan import BOX, TRAY_X, TRAY_Y


def scan_tray(depth, camera_position, camera_rotation, fx, fy,
              tray_frame_position, tray_frame_rotation, floor_z_m,
              *, size_tolerance_m=.035, height_tolerance_m=.025, rgb=None):
    """Return tray-frame box observations. IDs are per-scan, not persistent.

     is the pedestal-frame origin in world coordinates;
     is the tray floor height in that frame. Refuse to infer unseen
    boxes: callers must independently check coverage and detection confidence.
    """
    origin = np.asarray(tray_frame_position, float)
    rotation = np.asarray(tray_frame_rotation, float)
    if origin.shape != (3,) or rotation.shape != (3, 3):
        raise ValueError('invalid tray calibration')
    detections = []
    for kind, (sx, sy, height) in BOX.items():
        # First detect individual boxes, then also handle flush-touching boxes of identical kind/height.
        for count in (1, 2, 3):
            if count > 1 and kind == 'L' and count > 2:
                continue
            target = (sx, sy * count)
            tol = size_tolerance_m if count == 1 else size_tolerance_m + 0.015
            candidates = detect_horizontal_box(depth, camera_position, camera_rotation,
                                               fx, fy, target, tolerance=tol, rgb=rgb)
            for candidate in candidates:
                center = rotation.T @ (np.asarray(candidate['center_world_m']) - origin)
                if not (TRAY_X[0] <= center[0] <= TRAY_X[1] and TRAY_Y[0] <= center[1] <= TRAY_Y[1]):
                    continue
                if abs(center[2] - (floor_z_m + height)) > height_tolerance_m:
                    continue
                for idx in range(count):
                    offset_y = (idx - (count - 1) / 2.0) * sy
                    cy = float(center[1] + offset_y)
                    if not (TRAY_Y[0] <= cy <= TRAY_Y[1]):
                        continue
                    detections.append({
                        'kind': kind,
                        'x_m': float(center[0]),
                        'y_m': cy,
                        'top_z_m': float(center[2]),
                        'size_error_m': candidate['size_error_m'] + (0.02 if count > 1 else 0.0),
                        'pixels': int(candidate['pixels'] // count),
                    })
    detections.sort(key=lambda d: d['size_error_m'])
    unique = []
    for d in detections:
        if not any(np.hypot(d['x_m'] - u['x_m'], d['y_m'] - u['y_m']) < 0.06 for u in unique):
            unique.append(d)
    unique.sort(key=lambda d: (d['y_m'], d['x_m']))
    for i, d in enumerate(unique):
        d['id'] = f'scan-{i+1}'
    return unique


def check_tray_visibility(depth, cpos, cam_rot, fx, fy, pp, pr, floor_local):
    h, w = depth.shape
    pts_local = []
    for x in np.linspace(TRAY_X[0] + 0.03, TRAY_X[1] - 0.03, 5):
        for y in np.linspace(TRAY_Y[0] + 0.04, TRAY_Y[1] - 0.04, 7):
            pts_local.append([x, y, floor_local + 0.30])
    pts_world = pp + np.asarray(pts_local) @ pr.T
    cam_pts = (pts_world - cpos) @ cam_rot
    visible = 0
    for cx, cy, cz in cam_pts:
        if cz >= -0.2:
            continue
        u = int(round((w - 1) / 2 + fx * cx / (-cz)))
        v = int(round((h - 1) / 2 - fy * cy / (-cz)))
        if 0 <= u < w and 0 <= v < h and np.isfinite(depth[v, u]):
            # Ensure arm is not hovering immediately beneath camera occluding tray.
            if depth[v, u] > 0.55:
                visible += 1
    return visible >= int(0.9 * len(pts_local))
