"""운반 손잡이 ArUco 마커 인식 → 손잡이 목 위치 · 범퍼 자세 추정 (순수 함수, cv2 + numpy).

좌표 규약
- 카메라: OpenCV 광학 좌표 (x 오른쪽, y 아래, z 앞). R_wc 열 = 광학 축의 월드 방향, p_wc = 카메라 원점.
- 범퍼 루트(Front_Bumper.usd): x 앞면, y 긴 축, z 위. 손잡이 neg 는 y<0, pos 는 y>0.
- layout[side] = {'center_root': [x, z], 'neck_root_xz': [x, z], 'size_m': s, 'id': n}, layout['y_abs'] = 0.60
라벨 이미지 열(+u) = 루트 +y, 행(+v) = 판 경사 앞 방향 → 마커 좌표(x 오른쪽, y 위, z 바깥)의 x 축 = 루트 +y.
"""
import math
from typing import Dict, Optional

import numpy as np

ARUCO_DICT = 'DICT_4X4_50'


def aruco_marker_image(marker_id: int, px: int) -> np.ndarray:
    """OpenCV 4.6(drawMarker) / 4.7+(generateImageMarker) 공용."""
    import cv2
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(dic, int(marker_id), int(px))
    return cv2.aruco.drawMarker(dic, int(marker_id), int(px))


def _detect(gray):
    import cv2
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
    if hasattr(cv2.aruco, 'ArucoDetector'):
        prm = cv2.aruco.DetectorParameters()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return cv2.aruco.ArucoDetector(dic, prm).detectMarkers(gray)
    prm = cv2.aruco.DetectorParameters_create()
    prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.detectMarkers(gray, dic, parameters=prm)


def detect_marker(rgb: np.ndarray, depth: Optional[np.ndarray], K: np.ndarray, R_wc: np.ndarray, p_wc: np.ndarray,
                  marker_id: int, size_m: float) -> Optional[dict]:
    """영상에서 marker_id 를 찾아 월드 중심·축을 돌려준다. 없으면 None."""
    import cv2
    gray = cv2.cvtColor(np.ascontiguousarray(rgb[:, :, :3]).astype(np.uint8), cv2.COLOR_RGB2GRAY)
    corners, ids, _ = _detect(gray)
    if ids is None:
        return None
    hit = [i for i, v in enumerate(ids.ravel()) if int(v) == int(marker_id)]
    if not hit:
        return None
    c = corners[hit[0]].reshape(4, 2).astype(np.float64)
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, c, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
    reproj = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - c) ** 2, axis=1))))
    R_cm, _ = cv2.Rodrigues(rvec)
    t = tvec.reshape(3)
    depth_z = None
    if depth is not None:
        # 깊이 영상으로 거리 보정: 마커 안쪽 픽셀의 깊이 중앙값 (경계 제외)
        mask = np.zeros(depth.shape[:2], np.uint8)
        ctr = c.mean(axis=0)
        cv2.fillConvexPoly(mask, (ctr + 0.7 * (c - ctr)).astype(np.int32), 1)
        vals = depth[mask.astype(bool)]
        vals = vals[np.isfinite(vals) & (vals > 0.05)]
        if vals.size > 20:
            depth_z = float(np.median(vals))
    t_used = t * (depth_z / t[2]) if depth_z else t
    return {
        'id': int(marker_id),
        'corners_px': c.tolist(),
        'reproj_px': round(reproj, 3),
        'pnp_z_m': round(float(t[2]), 4),
        'depth_z_m': None if depth_z is None else round(depth_z, 4),
        'center_w': (np.asarray(R_wc) @ t_used + np.asarray(p_wc)).tolist(),
        'xaxis_w': (np.asarray(R_wc) @ R_cm[:, 0]).tolist(),
        'normal_w': (np.asarray(R_wc) @ R_cm[:, 2]).tolist(),
    }


def estimate_bumper(det: Dict[str, dict], layout: dict) -> dict:
    """두 마커 중심으로 범퍼 루트 자세(수평 가정)와 손잡이 목 위치를 추정한다."""
    m_neg = np.asarray(det['neg']['center_w'], float)
    m_pos = np.asarray(det['pos']['center_w'], float)
    u = m_pos - m_neg
    u[2] = 0.0
    u /= max(np.linalg.norm(u), 1e-9)
    z = np.array([0.0, 0.0, 1.0])
    x = np.cross(u, z)
    R = np.column_stack([x, u, z])            # 루트 → 월드
    y_abs = float(layout['y_abs'])
    origins = []
    necks = {}
    for side, sgn, m in (('neg', -1.0, m_neg), ('pos', 1.0, m_pos)):
        cx, cz = layout[side]['center_root']
        origins.append(m - R @ np.array([cx, sgn * y_abs, cz]))
    o = 0.5 * (origins[0] + origins[1])
    for side, sgn in (('neg', -1.0), ('pos', 1.0)):
        nx, nz = layout[side]['neck_root_xz']
        necks[side] = o + R @ np.array([nx, sgn * y_abs, nz])
    # 일관성 지표: 두 마커 간 거리(설계 2*y_abs), 마커 x 축과 u 의 각도, 두 원점 추정 차이
    span = float(np.linalg.norm(m_pos - m_neg))
    ax_err = [math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(np.asarray(det[s]['xaxis_w']), u))))))
              for s in ('neg', 'pos')]
    return {
        'R_root': R, 'p_root': o, 'necks': necks,
        'span_m': span, 'span_err_mm': (span - 2 * y_abs) * 1000.0,
        'xaxis_vs_u_deg': ax_err,
        'origin_disagree_mm': float(np.linalg.norm(origins[0] - origins[1]) * 1000.0),
    }


def rb_pose_from_root(R_root: np.ndarray, p_root: np.ndarray, M_root_in_rb_rowvec: np.ndarray):
    """루트 자세 + (USD 행벡터 규약) 루트→강체 고정 행렬 → 강체 월드 자세 (R, p)."""
    Mrw = np.eye(4)
    Mrw[:3, :3] = np.asarray(R_root).T
    Mrw[3, :3] = np.asarray(p_root)
    Mbw = np.linalg.inv(np.asarray(M_root_in_rb_rowvec, float)) @ Mrw
    return Mbw[:3, :3].T.copy(), Mbw[3, :3].copy()


def rotm_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.asarray(q, float)
    return q / np.linalg.norm(q)
