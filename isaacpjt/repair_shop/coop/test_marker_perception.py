"""marker_perception 단위 테스트 (합성 영상):  python3 -m pytest -q isaacpjt/repair_shop/coop/test_marker_perception.py"""
import math
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from marker_perception import aruco_marker_image, detect_marker, estimate_bumper, rb_pose_from_root  # noqa: E402

W, H, F = 1280, 806, 640.0
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]], float)


def _render(marker_id, size, R_wm, p_wm, R_wc, p_wc, label=0.070):
    """마커 평면을 카메라로 투영한 합성 영상 (흰 라벨 + 회색 배경) 과 깊이."""
    px = 480
    m = int(round(px * size / label))
    tex = aruco_marker_image(marker_id, m)
    pad = (px - m) // 2
    tex = cv2.copyMakeBorder(tex, pad, px - m - pad, pad, px - m - pad, cv2.BORDER_CONSTANT, value=255)
    h = label / 2
    corners_m = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    Rcw = R_wc.T
    pts = []
    for cm in corners_m:
        pw = R_wm @ cm + p_wm
        pc = Rcw @ (pw - p_wc)
        pts.append(K @ (pc / pc[2]))
    dst = np.array([p[:2] for p in pts], np.float32)
    src = np.array([[0, 0], [px, 0], [px, px], [0, px]], np.float32)
    Hm = cv2.getPerspectiveTransform(src, dst)
    img = np.full((H, W), 90, np.uint8)
    warped = cv2.warpPerspective(tex, Hm, (W, H), borderValue=0)
    mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H)) > 0
    img[mask] = warped[mask]
    zc = (Rcw @ (p_wm - p_wc))[2]
    depth = np.full((H, W), zc, np.float32)
    return np.dstack([img, img, img]), depth


def _down_cam(p):
    # 광학 z = 월드 아래, x = 월드 +x, y = 월드 -y
    return np.column_stack([[1, 0, 0], [0, -1, 0], [0, 0, -1]]).astype(float), np.asarray(p, float)


def test_detect_center_within_2mm():
    R_wc, p_wc = _down_cam([0.03, -0.02, 0.45])
    ang = math.radians(19.0)
    R_wm = np.column_stack([[0, 1, 0], [-math.cos(ang), 0, math.sin(ang)], [math.sin(ang), 0, math.cos(ang)]])
    R_wm = np.column_stack([R_wm[:, 0], np.cross(R_wm[:, 2], R_wm[:, 0]), R_wm[:, 2]])
    p_wm = np.array([0.0, 0.0, 0.0])
    rgb, depth = _render(11, 0.050, R_wm, p_wm, R_wc, p_wc)
    d = detect_marker(rgb, depth, K, R_wc, p_wc, 11, 0.050)
    assert d is not None
    assert np.linalg.norm(np.asarray(d['center_w']) - p_wm) < 0.002
    assert np.dot(d['xaxis_w'], [0, 1, 0]) > 0.99
    assert detect_marker(rgb, depth, K, R_wc, p_wc, 10, 0.050) is None


def test_estimate_bumper_recovers_pose():
    yaw = math.radians(-90.0 + 1.5)
    R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    o = np.array([-13.2, 9.4, 0.455])
    layout = {'y_abs': 0.60,
              'neg': {'center_root': [-0.045, 0.31], 'neck_root_xz': [0.075, 0.38]},
              'pos': {'center_root': [-0.045, 0.31], 'neck_root_xz': [0.075, 0.38]}}
    det = {}
    for side, sgn in (('neg', -1), ('pos', 1)):
        det[side] = {'center_w': (o + R @ np.array([-0.045, sgn * 0.60, 0.31])).tolist(), 'xaxis_w': R[:, 1].tolist()}
    est = estimate_bumper(det, layout)
    assert np.linalg.norm(est['p_root'] - o) < 1e-9
    assert np.allclose(est['R_root'], R, atol=1e-9)
    assert np.linalg.norm(est['necks']['pos'] - (o + R @ np.array([0.075, 0.60, 0.38]))) < 1e-9
    # 강체 프레임 변환: 루트 = 강체 기준 (0.1, 0, 0) 이동만 있는 경우
    M = np.eye(4)
    M[3, :3] = [0.1, 0.0, 0.0]
    Rb, pb = rb_pose_from_root(est['R_root'], est['p_root'], M)
    assert np.allclose(Rb, R) and np.allclose(pb, o - R @ np.array([0.1, 0, 0]))
