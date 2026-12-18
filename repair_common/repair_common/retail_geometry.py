"""판매품 검출 선택 · 발자국 맞춤. Isaac 실행부(retail_plan)와 비전 서버가 같은 함수를 쓴다."""
import math

import numpy as np


# ── 검출 선택 ───────────────────────────────────────────────────────────
def blocked_by_front(det, detections, robot_xy, *, lateral_m=0.12, level_dz=0.20, depth_gap_m=0.04):
    """det 보다 로봇에 더 가까운(= 앞줄) 같은 층 · 같은 열 검출(종류 무관)이 있으면 그 검출을 돌려준다. 없으면 None.

    진열대가 로봇 쪽(+y)으로 열려 있으므로 '앞' = 로봇 방향 성분이 큰 쪽. 방향은 robot_xy → det 벡터로 정한다.
    """
    r = np.asarray(robot_xy, float).reshape(2)
    c = np.asarray(det['world'], float)
    axis = c[:2] - r
    axis /= max(1e-9, np.linalg.norm(axis))
    lat = np.array([-axis[1], axis[0]])
    for o in detections:
        if o is det:
            continue
        w = np.asarray(o.get('world', [np.nan] * 3), float)
        if not np.isfinite(w).all() or abs(w[2] - c[2]) > level_dz:
            continue
        d = w[:2] - c[:2]
        if abs(float(np.dot(d, lat))) < lateral_m and float(np.dot(d, axis)) < -depth_gap_m:
            return o
    return None


def choose_detection(detections, item, robot_xy, *, min_conf=0.35, z_range=(0.10, 1.60), lateral_m=0.12, return_all=False):
    """신뢰도 · 높이로 오검출을 거른 뒤, 앞줄에 가려지지 않은 같은 클래스 검출 중 로봇에 가장 가까운 것을 고른다.

    detections 전체(다른 종류 포함)를 가림 판정에 쓴다. 앞줄이 비어 있을 때만 뒷줄이 후보가 된다.
    """
    robot = np.asarray(robot_xy, float).reshape(2)

    def valid(d):
        return (float(d.get('confidence', 0)) >= min_conf and np.isfinite(np.asarray(d.get('world', [np.nan] * 3), float)).all()
                and z_range[0] <= float(d['world'][2]) <= z_range[1])
    pool = [d for d in detections if valid(d)]
    ok = [d for d in pool if d.get('class') == item]
    if not ok:
        raise ValueError('target not detected')
    free = [d for d in ok if blocked_by_front(d, pool, robot, lateral_m=lateral_m) is None]
    if not free:
        raise ValueError('target blocked by front row')
    # 같은 열의 층들은 xy 가 같다 → 거리를 10 cm 단위로 묶고 같은 묶음에서는 낮은 층을 먼저 (결정적)
    ranked = sorted(free, key=lambda d: (round(float(np.linalg.norm(np.asarray(d['world'][:2]) - robot)) / 0.10), float(d['world'][2])))
    return ranked if return_all else ranked[0]


def fit_footprint(points_xy, camera_xy, dims, *, step_deg=1.0, grid_m=0.004, search_m=0.06):
    """카메라에서 보이는 윗쪽 수평 단면의 점(L자 또는 한 변)에 크기를 아는 직사각형을 맞춘다.

    points_xy: (N,2) 월드 xy · camera_xy: 카메라 xy · dims: (긴 변, 짧은 변).
    직사각형은 점들 뒤쪽(카메라 반대편)에 있다. 점이 카메라를 향한 변 위에 놓인다는 조건으로 yaw(긴 변 방향, 0~180°)와 중심을 구한다.
    돌려주는 값: center(2), yaw_long(rad, 긴 변 방향), residual_m(점-변 평균 거리), n.
    """
    P = np.asarray(points_xy, float).reshape(-1, 2)
    if len(P) < 12:
        raise ValueError('too few points')
    cam = np.asarray(camera_xy, float).reshape(2)
    a, b = float(dims[0]), float(dims[1])
    c0 = P.mean(0)
    away = c0 - cam
    away /= max(1e-9, np.linalg.norm(away))
    best = None
    offs = np.arange(-search_m, search_m + 1e-9, grid_m)
    for th in np.deg2rad(np.arange(0.0, 180.0, step_deg)):
        eu = np.array([math.cos(th), math.sin(th)])
        ev = np.array([-eu[1], eu[0]])
        half = np.array([a / 2, b / 2])
        # 카메라를 정면으로 마주보는 변의 길이보다 관측 점 폭이 크게 짧으면 90° 뒤집힌 해(예: 65 mm 앞면이 105 mm 변 위에 겹침)에 페널티
        Pu, Pv = P @ eu, P @ ev
        span_u = float(np.percentile(Pu, 98) - np.percentile(Pu, 2))
        span_v = float(np.percentile(Pv, 98) - np.percentile(Pv, 2))
        face_deficit = max(0.0, a - span_u) if abs(float(np.dot(ev, away))) > abs(float(np.dot(eu, away))) else max(0.0, b - span_v)
        # 후보 중심: 점 평균에서 카메라 반대쪽으로 0~max(half) 이동 + 격자 탐색
        base = c0 + away * 0.5 * min(a, b) * 0.5
        cx = base[0] + offs[:, None, None]
        cy = base[1] + offs[None, :, None]
        d = P[None, None, :, :] - np.stack(np.broadcast_arrays(cx, cy), -1)          # (i,j,N,2)
        u = d @ eu
        v = d @ ev
        qu, qv = np.abs(u) - half[0], np.abs(v) - half[1]
        sdf = np.maximum(qu, qv)                                                      # 안쪽 < 0
        # 가장 가까운 변의 바깥 법선이 카메라를 향해야 한다 (뒷면 점 배제)
        side_is_u = qu >= qv
        nrm_u = np.sign(u)[..., None] * eu
        nrm_v = np.sign(v)[..., None] * ev
        normal = np.where(side_is_u[..., None], nrm_u, nrm_v)
        ctr = np.stack(np.broadcast_arrays(cx, cy), -1)                                # (i,j,1,2)
        facing = np.sum(normal * (cam - ctr), axis=-1) > 0
        cost = np.mean(np.abs(sdf) + np.where(facing, 0.0, 0.02), axis=-1) + 0.08 * face_deficit
        i, j = np.unravel_index(int(np.argmin(cost)), cost.shape)
        if best is None or cost[i, j] < best[0]:
            best = (float(cost[i, j]), th, np.array([base[0] + offs[i], base[1] + offs[j]]))
    cost, th, center = best
    return {'center': center, 'yaw_long': float(th), 'residual_m': cost, 'n': int(len(P))}
