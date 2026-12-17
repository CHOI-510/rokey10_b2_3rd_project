"""Classical RGB-D box top estimation; no simulator labels or learned models."""
import numpy as np


def detect_horizontal_box(depth, camera_position, camera_rotation, fx, fy, target_size, tolerance=0.065, plane_axis=2, rgb=None, *, principal_point=None):
    """Find rectangular horizontal surfaces from metric depth and a USD camera pose.

    camera_rotation maps USD camera coordinates (right, up, back) to world.
    Returns candidate centers and dimensions in meters, sorted by size error.
    This is geometry only; callers must reject ambiguity and collisions.
    """
    import cv2

    if plane_axis not in (0, 1, 2):
        raise ValueError("invalid plane axis")
    axes = [a for a in range(3) if a != plane_axis]
    depth = np.asarray(depth, np.float32)
    if depth.ndim != 2 or not np.isfinite([fx, fy]).all() or min(fx, fy) <= 0:
        raise ValueError("invalid depth or intrinsics")
    h, w = depth.shape
    cx, cy = principal_point if principal_point is not None else ((w - 1) / 2, (h - 1) / 2)
    if not np.isfinite([cx, cy]).all():
        raise ValueError("invalid principal point")
    yy, xx = np.indices((h, w), dtype=np.float32)
    xyz = np.stack(((xx-cx)*depth/fx, -(yy-cy)*depth/fy, -depth), axis=-1)
    points = xyz @ np.asarray(camera_rotation, float).T + np.asarray(camera_position, float)
    valid = np.isfinite(depth) & (depth > 0.05) & (depth < 3.0)
    dx = points[1:-1, 2:] - points[1:-1, :-2]
    dy = points[2:, 1:-1] - points[:-2, 1:-1]
    normal = np.cross(dx, dy)
    norm = np.linalg.norm(normal, axis=2)
    flat = np.zeros_like(valid)
    flat[1:-1, 1:-1] = (norm > 1e-8) & (np.abs(normal[:,:,plane_axis]) / np.maximum(norm, 1e-8) > 0.94)
    valid &= flat
    boundary = None
    if rgb is not None:
        rgb = np.asarray(rgb, dtype=np.uint8)
        if rgb.shape[:2] != depth.shape or rgb.ndim != 3 or rgb.shape[2] < 3:
            raise ValueError("RGB/depth shape mismatch")
        gray = cv2.cvtColor(rgb[:,:,:3], cv2.COLOR_RGB2GRAY)
        boundary = cv2.dilate(cv2.Canny(gray, 30, 80), np.ones((2,2),np.uint8))
    sizes = np.sort(np.asarray(target_size[:2], dtype=float))
    results = []
    z = points[:,:,plane_axis]
    if not np.any(valid):
        return results
    for zbin in np.unique(np.rint(z[valid] / 0.015).astype(int)):
        mask = (valid & (np.abs(z - zbin*0.015) < 0.012)).astype(np.uint8)
        if boundary is None:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3,3), np.uint8))
        else:
            # Preserve colour edges that separate adjacent, same-height boxes.
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2,2), np.uint8))
            mask[boundary > 0] = 0
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        for label in range(1, count):
            if stats[label, cv2.CC_STAT_AREA] < 180:
                continue
            selected = (labels == label) & valid
            p = points[selected]
            if len(p) < 180:
                continue
            rect = cv2.minAreaRect(p[:,axes].astype(np.float32))
            dims = np.sort(np.asarray(rect[1], float))
            error = float(np.max(np.abs(dims - sizes)))
            if error > tolerance:
                continue
            center = np.zeros(3)
            center[axes] = rect[0]
            center[plane_axis] = np.median(p[:,plane_axis])
            results.append({"center_world_m": center.tolist(),
                            "size_m": dims.tolist(), "size_error_m": error, "pixels": int(len(p)),
                            "angle_deg": float(rect[2])})
    return sorted(results, key=lambda item: item["size_error_m"])
