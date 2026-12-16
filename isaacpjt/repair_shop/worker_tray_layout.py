"""작업자 트레이(Tray1) 스캔 기반 배치 계획 — 흡착 로봇(박스)과 투핑거 로봇(공구상자·진열대 물품)이 공통으로 쓴다.

내려놓기 전에 트레이를 한 번 스캔(깊이)해 점유 격자를 만들고, 그 위에서 물품 발자국(footprint)이 들어갈
빈 자리를 찾는다. 시뮬레이터 정답(GT)은 쓰지 않고 깊이 영상과 카메라 보정만 쓴다. 좌표는 모두 world 프레임.
이 모듈은 계획만 한다: 실제 이동·충돌은 호출한 로봇 쪽에서 확인한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# Tray1 윗면 world 경계 (x_min, x_max, y_min, y_max) — suction/multi_box_plan.WORKER_TRAY_BOUNDS 와 같다.
WORKER_TRAY_BOUNDS = (0.9, 2.1, 5.2, 6.0)
CELL_M = 0.01
EDGE_MARGIN_M = 0.02      # 트레이 가장자리 여유
ITEM_GAP_M = 0.05         # 물품 사이 여유 (그리퍼 손가락 · 흡착판이 들어갈 틈 + 놓은 뒤 이탈 여유: 시험에서 놓은 직후 최대 5 cm 미끄러진 사례가 있었다)


@dataclass(frozen=True)
class TraySlot:
    x_m: float
    y_m: float
    yaw_deg: float        # 0 = 발자국 긴 변이 world x, 90 = world y
    size_x_m: float       # 회전 적용 뒤 world x, y 방향 크기
    size_y_m: float


def occupancy_from_depth(depth, camera_position, camera_rotation, fx, fy, *, surface_z_m,
                         bounds=WORKER_TRAY_BOUNDS, cell_m=CELL_M, min_height_m=0.02,
                         cx=None, cy=None):
    """깊이 영상 → 트레이 점유 격자.

    camera_rotation: 카메라 → world 회전 (카메라 +z 가 전방, +x 오른쪽, +y 아래: OpenCV 규약).
    surface_z_m: 트레이 윗면 높이. 이보다 min_height_m 이상 높은 점이 있는 칸을 '점유'로 본다.
    반환: (occupied[bool, nx×ny], seen[bool, nx×ny]) — seen 이 False 인 칸은 못 본 칸이므로 호출자가 점유로 취급한다.

    """
    d = np.asarray(depth, float)
    if d.ndim != 2:
        raise ValueError('depth must be 2-D')
    h, w = d.shape
    cx = (w - 1) / 2.0 if cx is None else cx
    cy = (h - 1) / 2.0 if cy is None else cy
    v, u = np.mgrid[0:h, 0:w]
    ok = np.isfinite(d) & (d > 0.05)
    z = d[ok]
    pts_cam = np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z], axis=1)
    pts = pts_cam @ np.asarray(camera_rotation, float).T + np.asarray(camera_position, float)
    x_min, x_max, y_min, y_max = bounds
    nx = int(round((x_max - x_min) / cell_m))
    ny = int(round((y_max - y_min) / cell_m))
    ix = np.floor((pts[:, 0] - x_min) / cell_m).astype(int)
    iy = np.floor((pts[:, 1] - y_min) / cell_m).astype(int)
    inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    ix, iy, pz = ix[inside], iy[inside], pts[inside, 2]
    seen = np.zeros((nx, ny), bool)
    occupied = np.zeros((nx, ny), bool)
    seen[ix, iy] = True
    tall = pz - surface_z_m >= min_height_m
    occupied[ix[tall], iy[tall]] = True
    return occupied, seen


def _inflate(mask, radius_cells):
    if radius_cells <= 0:
        return mask.copy()
    out = mask.copy()
    for dx in range(-radius_cells, radius_cells + 1):
        for dy in range(-radius_cells, radius_cells + 1):
            if dx == 0 and dy == 0:
                continue
            shifted = np.zeros_like(mask)
            xs = slice(max(dx, 0), mask.shape[0] + min(dx, 0))
            xd = slice(max(-dx, 0), mask.shape[0] + min(-dx, 0))
            ys = slice(max(dy, 0), mask.shape[1] + min(dy, 0))
            yd = slice(max(-dy, 0), mask.shape[1] + min(-dy, 0))
            shifted[xd, yd] = mask[xs, ys]
            out |= shifted
    return out


def plan_slot(occupied, seen, footprint_xy_m, *, bounds=WORKER_TRAY_BOUNDS, cell_m=CELL_M,
              gap_m=ITEM_GAP_M, edge_margin_m=EDGE_MARGIN_M, reference_xy=None,
              allow_rotate=True, reach_radius_m=None, reach_xy=None, accept_slot=None):
    """점유 격자에서 footprint(x, y 크기)가 들어가는 가장 좋은 빈 자리를 찾는다.

    못 본 칸(seen=False)은 점유로 취급한다. 후보 중 reference_xy(로봇이 서는 쪽 · 기본은 트레이 가까운 모서리)에
    가장 가까운 자리를 고른다. reach_radius_m 가 있으면 reach_xy(없으면 reference_xy, 보통 로봇 베이스)에서 그 반경 안의 자리만 쓴다 (팔 도달 범위).
    accept_slot은 거리순 후보를 검사한다. False는 후보 거부, None은 검사 종료다.
    자리가 없으면 None.
    """
    x_min, x_max, y_min, y_max = bounds
    blocked = ~np.asarray(seen, bool) | np.asarray(occupied, bool)
    blocked = _inflate(blocked, int(math.ceil(gap_m / cell_m)))
    nx, ny = blocked.shape
    if reference_xy is None:
        reference_xy = (x_min, y_min)
    margin = int(math.ceil(edge_margin_m / cell_m))
    orientations = [(0.0, footprint_xy_m[0], footprint_xy_m[1])]
    if allow_rotate and abs(footprint_xy_m[0] - footprint_xy_m[1]) > 1e-6:
        orientations.append((90.0, footprint_xy_m[1], footprint_xy_m[0]))
    # 적분 영상으로 직사각형 안의 막힌 칸 수를 O(1) 로 센다.
    integral = np.pad(blocked.astype(np.int32).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    best, best_cost = None, None
    candidates = []
    for yaw, sx, sy in orientations:
        wx = int(math.ceil(sx / cell_m))
        wy = int(math.ceil(sy / cell_m))
        for i in range(margin, nx - wx - margin + 1):
            for j in range(margin, ny - wy - margin + 1):
                count = (integral[i + wx, j + wy] - integral[i, j + wy]
                         - integral[i + wx, j] + integral[i, j])
                if count:
                    continue
                cxm = x_min + (i + wx / 2.0) * cell_m
                cym = y_min + (j + wy / 2.0) * cell_m
                dist = math.hypot(cxm - reference_xy[0], cym - reference_xy[1])
                if reach_radius_m is not None:
                    rc = reference_xy if reach_xy is None else reach_xy
                    if math.hypot(cxm - rc[0], cym - rc[1]) > reach_radius_m:
                        continue
                cost = dist + (0.02 if yaw else 0.0)
                if accept_slot is not None:
                    candidates.append((cost, TraySlot(cxm, cym, yaw, wx * cell_m, wy * cell_m)))
                elif best_cost is None or cost < best_cost - 1e-9:
                    best, best_cost = TraySlot(cxm, cym, yaw, wx * cell_m, wy * cell_m), cost
    if accept_slot is not None:
        candidates.sort(key=lambda entry: entry[0])
        for _, candidate in candidates:
            verdict = accept_slot(candidate)
            if verdict is None:
                break
            if verdict:
                return candidate
    return best


def mark_placed(occupied, slot: TraySlot, *, bounds=WORKER_TRAY_BOUNDS, cell_m=CELL_M):
    """방금 내려놓은 자리를 점유로 기록한다 (재스캔 전 임시). 새 격자를 반환한다."""
    out = np.asarray(occupied, bool).copy()
    x_min, _, y_min, _ = bounds
    i0 = int(round((slot.x_m - slot.size_x_m / 2 - x_min) / cell_m))
    j0 = int(round((slot.y_m - slot.size_y_m / 2 - y_min) / cell_m))
    i1 = i0 + int(round(slot.size_x_m / cell_m))
    j1 = j0 + int(round(slot.size_y_m / cell_m))
    out[max(i0, 0):i1, max(j0, 0):j1] = True
    return out
