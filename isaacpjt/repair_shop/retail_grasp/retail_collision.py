"""팔 충돌 메시 꼭짓점 기반 간격 검사 (Isaac 런타임).

현재 자세에서 각 링크의 충돌 메시 점을 Lula FK 프레임 기준으로 한 번 저장하고(= 두 좌표계 관례 차이를 흡수),
후보 관절해 q 마다 FK 로 옮겨 장면 상자(판 · 기둥 · 이웃 품목 AABB)와의 최소 거리를 잰다.
음수 = 겹침. 접촉 보고(RetailPick.collisions)가 마지막 안전망이고, 이 검사는 실행 전에 거르는 용도다.
"""
import math
import numpy as np
from pxr import Usd, UsdGeom

from arm_link import world_pose, _quat_to_rotm

# (Lula FK 프레임, 이 프레임에 붙는 USD 링크 이름 규칙)
GROUPS = (
    ('upper_arm_link', ('ur_upper_arm_link',)),
    ('forearm_link', ('ur_forearm_link',)),
    ('wrist_1_link', ('ur_wrist_1_link',)),
    ('wrist_2_link', ('ur_wrist_2_link',)),
    ('tool0', ('ur_wrist_3_link', 'gripper_', 'd455')),     # 손목3 이후는 한 몸 (그리퍼는 열린 상태에서 저장)
)


def _link_mesh_points(stage, link_prim):
    """링크 prim 아래 충돌 형상 정점을 링크 로컬 좌표로 (초기 USD 변환 기준 상대 변환)."""
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    inv_link = cache.GetLocalToWorldTransform(link_prim).GetInverse()
    pts = []
    for p in Usd.PrimRange(link_prim, Usd.TraverseInstanceProxies()):
        if '/collisions' not in str(p.GetPath()):
            continue
        if p.IsA(UsdGeom.Mesh):
            raw = UsdGeom.Mesh(p).GetPointsAttr().Get()
            if not raw:
                continue
            arr = np.asarray(raw, float)
        elif p.IsA(UsdGeom.Cube):
            h = 0.5 * float(UsdGeom.Cube(p).GetSizeAttr().Get() or 1.0)
            arr = np.array([[sx * h, sy * h, sz * h] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
        else:
            continue
        M = cache.GetLocalToWorldTransform(p) * inv_link                 # 행벡터 규약: 점 @ M
        R = np.array([[M[i][j] for j in range(3)] for i in range(3)], float)
        t = np.array([M[3][0], M[3][1], M[3][2]], float)
        pts.append(arr @ R + t)
    return np.vstack(pts) if pts else np.zeros((0, 3))


def hull_surface_samples(P, rng, n=1200, voxel_m=0.0045):
    """볼록 껍질 표면을 표본으로 채운 뒤 4.5 mm 격자로 중복 정점을 줄여 GUI 멈춤 없이 정밀 간격을 계산한다."""
    try:
        from scipy.spatial import ConvexHull
        hull = ConvexHull(P)
        tri = P[hull.simplices]                                          # (F,3,3)
        area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        idx = rng.choice(len(tri), n, p=area / area.sum())
        u, v = rng.random(n), rng.random(n)
        flip = u + v > 1
        u, v = np.where(flip, 1 - u, u), np.where(flip, 1 - v, v)
        t = tri[idx]
        pts = np.vstack([P[hull.vertices], t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0])])
    except Exception:
        pts = P
    if voxel_m and len(pts) > 200:
        _, keep = np.unique(np.round(pts / voxel_m).astype(np.int32), axis=0, return_index=True)
        pts = pts[np.sort(keep)]
    return pts


class ArmCollisionModel:
    def __init__(self, stage, rcfg, motion, max_points=1500, seed=0):
        self.motion = motion
        root = stage.GetPrimAtPath(rcfg['prim'])
        rng = np.random.default_rng(seed)
        self.refresh_base()
        q_now = np.asarray(motion._positions(motion.arm), float)
        self.groups = []
        links = [p for p in Usd.PrimRange(root) if p.GetName() != 'collisions']
        frames_ok = set(motion.ik.get_all_frame_names())
        for frame, names in GROUPS:
            if frame not in frames_ok:
                continue
            pts_local = []
            for prim in links:
                nm = prim.GetName()
                if not any(nm == n or (n.endswith('_') and nm.startswith(n)) or (n == 'd455' and nm.startswith('d455')) for n in names):
                    continue
                if prim.GetParent().GetName() in ('collisions',) or '/collisions' in str(prim.GetPath()):
                    continue
                lp = _link_mesh_points(stage, prim)
                if not len(lp):
                    continue
                wp = world_pose(str(prim.GetPath()))
                if wp is None:
                    continue
                pts_local.append(lp @ _quat_to_rotm(wp[1]).T + np.asarray(wp[0], float))          # 현재 월드 정점
            if not pts_local:
                continue
            pw = np.vstack(pts_local)
            if len(pw) > max_points:
                pw = pw[rng.choice(len(pw), max_points, replace=False)]
            p_f, R_f = motion.ik.compute_forward_kinematics(frame, q_now)
            R_f = np.asarray(R_f, float).reshape(3, 3)
            local = (pw - np.asarray(p_f, float)) @ R_f                                         # Lula 프레임 로컬
            self.groups.append((frame, hull_surface_samples(local, rng)))
        self.n_points = {f: len(p) for f, p in self.groups}

    def refresh_base(self):
        bp = world_pose(self.motion.base)
        if bp is not None:
            self.motion.ik.set_robot_base_pose(*bp)

    def world_points(self, q):
        motion = self.motion
        q_arr = np.asarray(q, float)
        out = []
        for frame, local in self.groups:
            p_f, R_f = motion.ik.compute_forward_kinematics(frame, q_arr)
            out.append(local @ np.asarray(R_f, float).reshape(3, 3).T + np.asarray(p_f, float))
        return np.vstack(out)

    def clearance(self, q, boxes, margin_points=None):
        """boxes: [(lo, hi), ...] (월드 AABB). 반환 (최소 거리, 가장 가까운 상자 인덱스)."""
        P = self.world_points(q)
        return box_clearance(P, boxes)


def box_clearance(P, boxes):
    lo = np.array([b[0] for b in boxes], float)[None, :, :]        # (1,M,3)
    hi = np.array([b[1] for b in boxes], float)[None, :, :]
    Pn = P[:, None, :]
    outside = np.maximum(np.maximum(lo - Pn, Pn - hi), 0.0)
    d_sq = np.einsum('ijk,ijk->ij', outside, outside)               # (N,M) 제곱 거리 (전 점 sqrt 생략)
    if np.any(d_sq == 0.0):
        pen = np.minimum(Pn - lo, hi - Pn).min(axis=2)
        d = np.where(d_sq == 0.0, -pen, np.sqrt(d_sq))
        flat = int(np.argmin(d))
        i, j = divmod(flat, d.shape[1])
        return float(d[i, j]), j
    flat = int(np.argmin(d_sq))
    i, j = divmod(flat, d_sq.shape[1])
    return math.sqrt(float(d_sq[i, j])), j
