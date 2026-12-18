"""정면 모델 마스크와 깊이 영상으로 접근 목표를 구한다 (Isaac 카메라 좌표계)."""
import math

import numpy as np


def project_mask_center(mask, depth, fx, fy, cx, cy, camera_rotation, camera_position, min_pixels=30):
    mask = np.asarray(mask, dtype=bool)
    depth = np.asarray(depth, dtype=float)
    if mask.shape != depth.shape or mask.ndim != 2 or fx <= 0 or fy <= 0:
        raise ValueError('invalid mask, depth or camera intrinsics')
    valid = mask & np.isfinite(depth) & (depth > 0.2) & (depth < 10.0)
    rows, cols = np.nonzero(valid)
    if len(rows) < min_pixels:
        raise ValueError('insufficient valid target depth')
    d = depth[valid]
    # 다른 물체나 배경 깊이의 영향을 줄인다.
    median = np.median(d)
    keep = np.abs(d - median) <= 0.10
    if np.count_nonzero(keep) < min_pixels:
        raise ValueError('insufficient consistent target depth')
    rows, cols, d = rows[keep], cols[keep], d[keep]
    points = np.column_stack(((cols - cx) * d / fx, -(rows - cy) * d / fy, -d))
    rotation = np.asarray(camera_rotation, dtype=float).reshape(3, 3)
    position = np.asarray(camera_position, dtype=float).reshape(3)
    return np.median(points @ rotation.T + position, axis=0)


def suppress_cross_class(detections, radius_m=0.06):
    """같은 자리(월드 xy 반경 radius_m)에서 서로 다른 클래스가 겹쳐 검출되면 신뢰도 높은 것만 남긴다 (A/B 오탐 방지)."""
    ordered = sorted(detections, key=lambda d: -float(d.get('confidence', 0.0)))
    kept = []
    for d in ordered:
        xy = np.asarray(d['world'][:2], dtype=float)
        if any(k['class'] != d['class'] and np.linalg.norm(np.asarray(k['world'][:2], dtype=float) - xy) < radius_m
               for k in kept):
            continue
        kept.append(d)
    return kept


def choose_target(detections, item, robot_xy, min_conf=0.35, z_range=(0.30, 0.90)):
    """신뢰도와 높이(테이블 위 상자 범위)로 오검출을 거른 뒤 로봇에 가장 가까운 것을 고른다."""
    robot = np.asarray(robot_xy, dtype=float).reshape(2)
    matches = [d for d in detections if d.get('class') == item and
               np.isfinite(np.asarray(d.get('world', [np.nan] * 3), dtype=float)).all() and
               float(d.get('confidence', 0.0)) >= min_conf and z_range[0] <= float(d['world'][2]) <= z_range[1]]
    if not matches:
        raise ValueError('target not detected')
    return min(matches, key=lambda d: np.linalg.norm(np.asarray(d['world'][:2]) - robot))


def approach_goal(target_world, facing_yaw, standoff_m):
    if not math.isfinite(standoff_m) or standoff_m <= 0:
        raise ValueError('invalid standoff')
    x, y = np.asarray(target_world, dtype=float)[:2]
    if not all(math.isfinite(v) for v in (x, y, facing_yaw)):
        raise ValueError('invalid target')
    return (float(x - math.cos(facing_yaw) * standoff_m),
            float(y - math.sin(facing_yaw) * standoff_m), float(facing_yaw))
