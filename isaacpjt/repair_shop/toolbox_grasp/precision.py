"""Existing close-range depth segmentation, independent of Isaac motion."""
import numpy as np

from .errors import finish


def refine_body(points, store_xy, hook_fraction, *, diagnostics=False):
    """Return table height, box center and principal axis in the world frame."""
    pts = np.asarray(points, dtype=float)
    # ── 2) CV: 테이블 평면 · 높이층 · 손잡이 바 ────────────────────────────
    near = np.linalg.norm(pts[:, :2] - store_xy, axis=1) < 0.40
    P = pts[near]
    hz, edges = np.histogram(P[:, 2], bins=np.arange(0.3, 1.6, 0.005))
    z_table = float(edges[np.argmax(hz)] + 0.0025)            # 가장 많은 층 = 테이블 상판
    obj = P[(P[:, 2] > z_table + 0.02) & (P[:, 2] < z_table + 0.45)]   # 공구상자 높이 범위
    if len(obj) < 200:
        finish(f'cv_no_object (n={len(obj)})')
    # 연결: 보관 위치에 가장 가까운 덩어리 (xy 격자 연결 성분)
    g = 0.01
    ij = np.floor(obj[:, :2] / g).astype(int)
    cells = {}
    for k, c in enumerate(map(tuple, ij)):
        cells.setdefault(c, []).append(k)
    seed = min(cells, key=lambda c: np.linalg.norm((np.array(c) + 0.5) * g - store_xy))
    comp, stack = {seed}, [seed]
    while stack:
        c = stack.pop()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (c[0] + dx, c[1] + dy)
                if n in cells and n not in comp:
                    comp.add(n)
                    stack.append(n)
    obj = obj[[k for c in comp for k in cells[c]]]
    z_top = float(np.percentile(obj[:, 2], 99.5))
    # 상자 윗면(최상단 6 mm 층)의 양 끝 중점 → 몸통 중심·긴 축 (손잡이 없음)
    bar = obj[obj[:, 2] > z_top - 0.006]
    if len(bar) < 30:
        finish(f'cv_no_body_top (n={len(bar)})')
    c0_ = bar[:, :2].mean(0)
    evals, evecs = np.linalg.eigh(np.cov((bar[:, :2] - c0_).T))
    u_bar = evecs[:, 1]
    pa_ = (bar[:, :2] - c0_) @ u_bar
    pp_ = (bar[:, :2] - c0_) @ evecs[:, 0]
    bar_len = float(np.percentile(pa_, 99) - np.percentile(pa_, 1))
    bar_wid = float(np.percentile(pp_, 99) - np.percentile(pp_, 1))
    cv_center_raw = c0_.copy()
    c_bar = c0_ + u_bar * float(np.percentile(pa_, 99) + np.percentile(pa_, 1)) / 2 + evecs[:, 0] * float(np.percentile(pp_, 99) + np.percentile(pp_, 1)) / 2
    top_band = bar
    bar_wid_top = bar_wid
    z_shell = z_top
    body = obj[obj[:, 2] < z_shell + 0.01]
    body_c = body[:, :2].mean(0) if len(body) else c_bar
    z_hook = z_shell + hook_fraction * (z_top - z_shell)
    cv = {'z_table': z_table, 'z_shell_top': z_shell, 'z_bar_top': z_top, 'bar_center_xy': c_bar.tolist(),
          'bar_axis_xy': u_bar.tolist(), 'bar_len': bar_len, 'bar_width': bar_wid, 'z_hook': z_hook,
          'window_h_est': z_top - z_shell - bar_wid, 'n_obj': int(len(obj)), 'n_bar': int(len(bar)),
          'body_center_xy': body_c.tolist(), 'bar_center_raw_xy': cv_center_raw.tolist(), 'bar_width_top': bar_wid_top, 'n_top': int(len(top_band))}
    return (cv, obj, bar) if diagnostics else cv


def depth_points_world(depth, cam_prim):
    """Back-project the original depth range and USD camera axes into world XYZ."""
    from pxr import Usd, UsdGeom

    H, W = depth.shape
    cam = UsdGeom.Camera(cam_prim)
    fl = cam.GetFocalLengthAttr().Get()
    hap = cam.GetHorizontalApertureAttr().Get()
    fx = W * fl / hap
    fy_ = fx
    cxp, cyp = W / 2.0, H / 2.0
    M = UsdGeom.Xformable(cam_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    Rc = np.array([[M[i][j] for j in range(3)] for i in range(3)]).T   # 열 = 카메라 축 (USD 행벡터 규약)
    tc = np.array(M.ExtractTranslation(), float)
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    ok = np.isfinite(depth) & (depth > 0.30) & (depth < 3.0)          # 0.30 m 이내 = 자기 손가락
    zc = depth[ok]
    xc = (uu[ok] - cxp) / fx * zc
    yc = (vv[ok] - cyp) / fy_ * zc
    pc_cam = np.stack([xc, -yc, -zc], 1)                     # USD 카메라: -Z 시선 · +Y 위
    Rn = Rc / np.linalg.norm(Rc, axis=0)
    pts = pc_cam @ Rn.T + tc

    return pts
