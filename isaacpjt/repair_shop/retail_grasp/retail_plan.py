"""진열대 품목 파지 계획의 순수 계산 (Isaac · ROS 의존 없음 → 단위 시험 가능).

실행부(runtime.py)와 시험 스크립트가 같은 함수를 쓴다. 관제 연동 때는 비전 노드가 같은 함수로 cv_pose 를 만들면 된다.
"""
import math
import re
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
RETAIL_ITEMS = ('bulb_box', 'engine_oil', 'washer_fluid')


def load_config(path=None):
    return yaml.safe_load(Path(path or HERE / 'retail_config.yaml').read_text(encoding='utf-8'))


def item_dims(item):
    """assets.yaml 의 size_m → (긴 변, 짧은 변, 높이). 원본은 한 곳(assets.yaml)뿐이다."""
    assets = yaml.safe_load((REPO / 'repair_common/config/assets.yaml').read_text(encoding='utf-8'))['assets']
    x, y, z = (float(v) for v in assets[item]['size_m'])
    return max(x, y), min(x, y), z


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
    return min(free, key=lambda d: (round(float(np.linalg.norm(np.asarray(d['world'][:2]) - robot)) / 0.10), float(d['world'][2])))


def rack_levels_z(shelf_tops, levels):
    """{level: 판 윗면 z} 중 대상 층만. 각 층 천장 = 바로 위 판의 아랫면(없으면 None)은 호출쪽이 따로 준다."""
    return {l: float(shelf_tops[l]) for l in levels if l in shelf_tops}


# ── 발자국 맞추기 (앞면 깊이 점 → 중심 · yaw) ───────────────────────────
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


# ── 파지 계획 ───────────────────────────────────────────────────────────
def grasp_plan(item, yaw_long, *, open_width_m, cfg):
    """닫힘축 · 폭 · 높이를 정한다. 닫힘축은 항상 짧은 변 방향(긴 변에 수직).

    돌려주는 값: {'closing_yaw': rad(0~π), 'width_m', 'grasp_h_m'(품목 바닥 위), 'item_h_m'}
    실패(열린 폭 부족)면 ValueError('item_wider_than_gripper_opening ...').
    """
    L, W, H = item_dims(item)
    g = cfg['grasp']
    width = W
    need = width + 2 * float(g['open_margin_m'])
    if open_width_m < need:
        raise ValueError(f'item_wider_than_gripper_opening: 폭 {width * 1000:.0f} mm + 여유 > 열린 폭 {open_width_m * 1000:.0f} mm')
    h = float((g.get('height_frac_by_item') or {}).get(item, g['height_frac'])) * H
    h = min(h, H - float(g['pad_half_len_m']) - 0.01)         # 패드가 윗면 밖으로 나가지 않게
    h = max(h, float(g['pad_half_len_m']) + 0.005)            # 패드가 바닥판을 파지 않게
    closing = (yaw_long + math.pi / 2) % math.pi
    return {'closing_yaw': closing, 'width_m': width, 'grasp_h_m': h, 'item_h_m': H, 'long_m': L}


def ceiling_check(item_h_m, shelf_top_z, ceiling_z, hand_above_tcp_m, cfg):
    """위에서 내려가는 손(그리퍼+손목)이 위층 판 아래로 들어가는지.

    하강 시작 시 패드 중심 z = 품목 윗면 + 패드 반길이 + 여유. 손 윗끝 = 그 위 hand_above_tcp_m.
    ceiling_z 가 None 이면(맨 윗층) 항상 통과. 반환 (ok, {'tcp_z', 'hand_top_z', 'clearance_m'}).
    """
    g = cfg['grasp']
    tcp_z = shelf_top_z + item_h_m + float(g['pad_half_len_m']) + float(g['pad_top_margin_m'])
    hand_top = tcp_z + hand_above_tcp_m
    if ceiling_z is None:
        return True, {'tcp_z': tcp_z, 'hand_top_z': hand_top, 'clearance_m': math.inf}
    clr = float(ceiling_z) - hand_top
    return clr >= float(g['ceiling_margin_m']), {'tcp_z': tcp_z, 'hand_top_z': hand_top, 'clearance_m': clr}


def capsule_box_clearance(chain, box_lo, box_hi, n_samples=10):
    """링크 캡슐 열(chain: [(p0, p1, radius), ...])과 축정렬 상자(box_lo, box_hi) 사이의 최소 간격(m).

    캡슐 축을 n_samples 점으로 나눠 점-상자 거리에서 반지름을 뺀 값의 최솟값. 음수 = 겹침(충돌).
    """
    lo, hi = np.asarray(box_lo, float), np.asarray(box_hi, float)
    worst = math.inf
    for p0, p1, r in chain:
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        for t in np.linspace(0.0, 1.0, n_samples):
            p = p0 + (p1 - p0) * t
            d = np.maximum(np.maximum(lo - p, p - hi), 0.0)
            worst = min(worst, float(np.linalg.norm(d)) - float(r))
    return worst


def retreat_distance(item_xy, shelf_front_y, approach_dir_xy, item_long_m, cfg):
    """품목을 곧게 빼내는 거리: 품목 중심 → 판 앞 가장자리 + 품목 반지름 + 여유."""
    n = np.asarray(approach_dir_xy, float)
    n = n / max(1e-9, np.linalg.norm(n))
    edge_gap = max(0.0, float(abs((np.asarray(item_xy, float)[1] - shelf_front_y) * n[1])))
    return edge_gap + 0.5 * float(item_long_m) + float(cfg['grasp']['retreat_extra_m'])


# ── 관절 경로 검사 (불필요한 큰 회전 방지) ──────────────────────────────
def joint_path_report(qs, max_travel_deg):
    """연속 관절 경로(각 점 6축 rad) → 관절별 누적 이동량(deg). 어느 관절이든 한도를 넘으면 ok=False."""
    q = np.asarray(qs, float)
    if len(q) < 2:
        return True, np.zeros(q.shape[1] if q.ndim == 2 else 0)
    travel = np.rad2deg(np.abs(np.diff(q, axis=0)).sum(0))
    return bool(np.all(travel <= float(max_travel_deg))), travel


def pose_sequence_report(named_qs, max_step_deg=200.0):
    """이름 붙은 관절 자세 열 → 인접 자세 사이 관절 최대 변화(deg)와 한도 초과 구간."""
    out, bad = [], []
    for (n0, q0), (n1, q1) in zip(named_qs[:-1], named_qs[1:]):
        d = float(np.rad2deg(np.max(np.abs(np.asarray(q1, float) - np.asarray(q0, float)))))
        out.append((n0, n1, d))
        if d > max_step_deg:
            bad.append((n0, n1, d))
    return out, bad


def find_item_prims(names, item, cfg):
    """prim 이름 목록에서 품목 규칙에 맞는 것의 {name: {level, col, row}}. 층은 int."""
    rx = re.compile(cfg['rack']['item_prims'][item])
    found = {}
    for n in names:
        m = rx.match(n)
        if m:
            gd = m.groupdict()
            found[n] = {'level': int(gd['level']), 'col': int(gd['col']), 'row': (gd.get('row') or '').strip('_')}
    return found


def to_base_frame(point_world, base_xy, base_yaw):
    """월드 → 로봇 차체 좌표 (앞, 왼쪽). cv_pose 계약: (x_fwd, y_left, z_world)."""
    d = np.asarray(point_world[:2], float) - np.asarray(base_xy, float)
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    return float(c * d[0] + s * d[1]), float(-s * d[0] + c * d[1])


# ── 로봇 트레이 안 품목 (위에서 본 깊이점 → 중심 · yaw · 윗면 높이) ──────────────
def fit_tray_item(points_xyz, surface_z, region_center_xy, region_half_xy, *, min_height_m=0.02, min_points=60):
    """트레이 홈 영역 안에서 홈 바닥보다 min_height_m 이상 솟은 점들의 발자국(최소 외접 직사각형)을 구한다.

    반환: center_xy(2), yaw_long(rad, 0~π, 긴 변 방향), extent_m(긴 변, 짧은 변), top_z(윗면), n.
    관제 연동 때는 같은 계약(center · yaw_long · top_z)을 ROS 비전 노드가 줘도 된다.
    """
    P = np.asarray(points_xyz, float).reshape(-1, 3)
    P = P[np.isfinite(P).all(axis=1)]
    c = np.asarray(region_center_xy, float)
    h = np.asarray(region_half_xy, float)
    sel = (np.abs(P[:, 0] - c[0]) <= h[0]) & (np.abs(P[:, 1] - c[1]) <= h[1]) & (P[:, 2] >= surface_z + min_height_m)
    Q = P[sel]
    if len(Q) < min_points:
        raise ValueError('tray item not visible')
    xy = Q[:, :2]
    mu = xy.mean(0)
    w, V = np.linalg.eigh(np.cov((xy - mu).T))
    axis = V[:, 1] if w[1] >= w[0] else V[:, 0]
    # 최소 외접 직사각형: 0~180° 탐색 (PCA 가 정방형에 가까울 때의 모호함 방지)
    best = None
    for th in np.deg2rad(np.arange(0.0, 180.0, 1.0)):
        e = np.array([math.cos(th), math.sin(th)])
        n = np.array([-e[1], e[0]])
        u, v = (xy - mu) @ e, (xy - mu) @ n
        area = (u.max() - u.min()) * (v.max() - v.min())
        if best is None or area < best[0] - 1e-9:
            best = (area, th, u.min(), u.max(), v.min(), v.max())
    _, th, u0, u1, v0, v1 = best
    e = np.array([math.cos(th), math.sin(th)])
    n = np.array([-e[1], e[0]])
    center = mu + e * 0.5 * (u0 + u1) + n * 0.5 * (v0 + v1)
    ext_u, ext_v = u1 - u0, v1 - v0
    yaw = th if ext_u >= ext_v else (th + math.pi / 2)
    return {'center_xy': center, 'yaw_long': float(yaw % math.pi), 'extent_m': (float(max(ext_u, ext_v)), float(min(ext_u, ext_v))),
            'top_z': float(np.percentile(Q[:, 2], 97)), 'n': int(len(Q))}


def nearest_equivalent(q_target, q_now, limits):
    """회전 관절 목표각을 2π 의 정수배만큼 옮겨 현재 각도에서 가장 가까운(한계 안) 같은 자세로 바꾼다 (불필요한 한 바퀴 회전 방지)."""
    q_t = np.asarray(q_target, float).copy()
    q_c = np.asarray(q_now, float)
    lim = np.asarray(limits, float)
    for j in range(len(q_t)):
        k = round((q_c[j] - q_t[j]) / (2 * math.pi))
        for kk in (k, k - 1 if k > 0 else k + 1, 0):
            cand = q_t[j] + 2 * math.pi * kk
            if lim[j, 0] <= cand <= lim[j, 1]:
                q_t[j] = cand
                break
    return q_t


def best_home(q_home, q_now, limits):
    """접힌 홈으로 가는 가장 덜 도는 목표. 같은 TCP 자세를 주는 손목 뒤집기(θ4+π, -θ5, θ6+π)와 2π 등가를 모두 후보로 비교한다."""
    q_home = np.asarray(q_home, float)
    flipped = q_home.copy()
    flipped[3] += math.pi
    flipped[4] = -flipped[4]
    flipped[5] += math.pi
    best = None
    for cand in (q_home, flipped):
        eq = nearest_equivalent(cand, q_now, limits)
        cost = float(np.max(np.abs(eq - np.asarray(q_now, float))))
        if best is None or cost < best[0]:
            best = (cost, eq)
    return best[1]
