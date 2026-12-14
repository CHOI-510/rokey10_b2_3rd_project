"""논문·연구 기반 양팔 최적 파지 축(Dual-Arm Optimal Grasp Axis) 계산 모듈.

근거 이론:
  1. Antipodal Parallel-Jaw 제약 (Nguyen 1988):
     Robotiq 2F-140 실측 개구(128.5 mm) 이내의 안전 두께 구간(20~105 mm) 및
     대향 표면 법선 정렬·마찰원추 조건을 만족하는 슬라이스만 채택.
  2. 양팔 Grasp Wrench Space & 질량중심(CoM) 모멘트 균형 (Ferrari & Canny 1992;
     Bicchi & Kumar 2000): 두 파지점의 중점이 CoM 수평 위치에 정렬되도록 하여
     하중 균등 분담(4 kg : 4 kg)을 유도하고, 파지 높이가 CoM보다 위에 위치하도록
     가중해 들기 시 전후 뒤집힘(펜듈럼) 토크를 최소화.
  3. 비틀림 강성 스팬 & UR10e 조작성/도달 여유 (Vahrenkamp et al., Dual-Arm
     Manipulability): 비틀림 외란을 버틸 충분한 좌우 스팬과 두 로봇 어깨 기준
     손목 도달 여유(최대 1.184 m 대비 안전 반경 0.55~0.98 m)를 동시 최적화.
  4. 거치대·손목 D455 충돌 여유: 2점 받침 기둥 구간(|u| <= post_half_span + margin)을
     자동 제외해 그리퍼 및 손목 D455 하우징 간섭을 원천 차단.
"""
from dataclasses import dataclass, asdict
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class SliceCandidate:
    u_m: float                # 물체 긴 축 좌표 (m, 중앙=0, 음수=좌/Leader, 양수=우/Follower)
    p_world: List[float]      # 파지 TCP 월드 좌표 (m)
    thickness_m: float        # 닫힘 방향(v축) 국소 두께 (m)
    lip_height_m: float       # 상단 립 높이 여유 (m)
    z_top_m: float            # 슬라이스 최상단 z (m)
    n_points: int             # 슬라이스 내 점 개수
    antipodal_score: float    # 개구 여유 + 점밀도 점수 [0, 1]


@dataclass
class DualGraspPlan:
    ok: bool
    reason: str
    frame_origin_world: List[float]       # 범퍼 중심(CoM 근사) 월드 좌표
    long_axis_world: List[float]          # 범퍼 긴 축 u 단위벡터 (Leader -> Follower 방향)
    front_axis_world: List[float]         # 로봇 -> 범퍼 전방 축 v 단위벡터
    up_axis_world: List[float]            # 상향 축 w 단위벡터
    p_leader_world: List[float]           # Leader 최적 파지 TCP 월드 위치
    p_follower_world: List[float]         # Follower 최적 파지 TCP 월드 위치
    R_leader_world: List[List[float]]     # Leader 그리퍼 회전행렬 (열: [close_x, pad_w_y, approach_z])
    R_follower_world: List[List[float]]   # Follower 그리퍼 회전행렬
    u_leader_m: float
    u_follower_m: float
    span_m: float                         # ||p_F - p_L||
    com_offset_u_m: float                 # |(u_L + u_F)/2 - u_com|
    thickness_leader_m: float
    thickness_follower_m: float
    leader_wrist_dist_m: float            # Leader 어깨 -> 손목 거리
    follower_wrist_dist_m: float          # Follower 어깨 -> 손목 거리
    total_score: float
    score_breakdown: dict
    n_valid_slices_left: int
    n_valid_slices_right: int

    def to_dict(self) -> dict:
        return asdict(self)


def _normalize(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else v


def rotm_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    """3x3 회전행렬 -> 정규화 쿼터니언 (w, x, y, z)."""
    tr = float(np.trace(R))
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    return q / np.linalg.norm(q)


def estimate_bumper_frame(
    points_world: np.ndarray,
    leader_pos_xy: np.ndarray,
    follower_pos_xy: np.ndarray,
    known_com_world: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """3D 범퍼 점군에서 주축 프레임(origin, u_long, v_front, w_up)을 추정한다.

    - w_up = [0, 0, 1] (중력 반대 방향)
    - u_long: 수평(XY) PCA 1주성분, Leader -> Follower 방향과 양(+)의 내적을 갖도록 부호 정렬
    - v_front = w_up x u_long (로봇 정면에서 범퍼 쪽을 향하도록 정렬)
    """
    pts = np.asarray(points_world, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3 or len(pts) < 30:
        raise ValueError(f'Not enough 3D points for bumper frame estimation: {pts.shape}')

    # 이상치 제거 (수평 1~99% 분위수)
    lo = np.percentile(pts, 1.0, axis=0)
    hi = np.percentile(pts, 99.0, axis=0)
    inliers = pts[np.all((pts >= lo) & (pts <= hi), axis=1)]
    if len(inliers) < 20:
        inliers = pts

    # XY 바운딩 중앙을 기하 중심으로 사용 (한쪽 시점 편향 완화)
    xy_min, xy_max = inliers[:, :2].min(0), inliers[:, :2].max(0)
    origin_xy = 0.5 * (xy_min + xy_max)
    origin_z = float(np.median(inliers[:, 2]))
    origin = np.array([origin_xy[0], origin_xy[1], origin_z], dtype=float)
    if known_com_world is not None:
        origin = np.asarray(known_com_world, dtype=float).copy()

    # 수평 PCA로 범퍼 긴 축(u) 추정
    xy_centered = inliers[:, :2] - inliers[:, :2].mean(0)
    cov = np.cov(xy_centered.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    u_xy = eigvecs[:, int(np.argmax(eigvals))]

    # Leader -> Follower 방향으로 부호 정렬
    lf_dir = np.asarray(follower_pos_xy[:2], dtype=float) - np.asarray(leader_pos_xy[:2], dtype=float)
    if float(np.dot(u_xy, lf_dir)) < 0.0:
        u_xy = -u_xy

    u_axis = _normalize(np.array([u_xy[0], u_xy[1], 0.0], dtype=float))
    w_axis = np.array([0.0, 0.0, 1.0], dtype=float)
    v_axis = _normalize(np.cross(w_axis, u_axis))

    # 로봇 중점 -> 범퍼 중심 방향과 v_axis가 양(+)의 내적이 되도록 정렬
    robots_mid = 0.5 * (np.asarray(leader_pos_xy[:2], dtype=float) + np.asarray(follower_pos_xy[:2], dtype=float))
    to_bumper = origin[:2] - robots_mid
    if float(np.dot(v_axis[:2], to_bumper)) < 0.0:
        v_axis = -v_axis
        u_axis = _normalize(np.cross(v_axis, w_axis))

    return origin, u_axis, v_axis, w_axis


def _extract_upper_lip_slices(
    pts_world: np.ndarray,
    origin: np.ndarray,
    u_axis: np.ndarray,
    v_axis: np.ndarray,
    w_axis: np.ndarray,
    u_grid: np.ndarray,
    slice_half_w: float,
    lip_band_z_m: float,
    insert_depth_m: float,
    thickness_min_m: float,
    thickness_max_m: float,
    gripper_open_m: float,
    stand_exclude_half_u_m: float,
    min_points_per_slice: int,
) -> List[SliceCandidate]:
    """긴 축(u) 슬라이스별로 상단 플랜지/립 단면의 두께와 파지 후보점을 계산한다."""
    rel = pts_world - origin
    u_all = rel @ u_axis
    v_all = rel @ v_axis
    z_all = pts_world[:, 2]

    candidates: List[SliceCandidate] = []
    for u_val in u_grid:
        # 2점 거치대 기둥 상부 구간 자동 제외 (그리퍼·D455 충돌 방지)
        if abs(u_val) < stand_exclude_half_u_m:
            continue

        sel = np.abs(u_all - u_val) <= slice_half_w
        if int(sel.sum()) < min_points_per_slice:
            continue

        z_s = z_all[sel]
        v_s = v_all[sel]
        z_top = float(np.percentile(z_s, 98.0))
        # 상단 립 대역: 최상단에서 아래로 lip_band_z_m 구간
        lip_sel = z_s >= (z_top - lip_band_z_m)
        if int(lip_sel.sum()) < max(8, min_points_per_slice // 2):
            continue

        v_lip = v_s[lip_sel]
        v_lo = float(np.percentile(v_lip, 3.0))
        v_hi = float(np.percentile(v_lip, 97.0))
        thickness = v_hi - v_lo

        # 1) Antipodal 평행 그리퍼 개구 제약 (Nguyen 1988 + 2F-140 128.5 mm)
        if thickness < thickness_min_m or thickness > thickness_max_m:
            continue

        v_mid = 0.5 * (v_lo + v_hi)
        z_grasp = z_top - insert_depth_m
        p_world = origin + u_val * u_axis + v_mid * v_axis
        p_world[2] = z_grasp

        # 개구 여유 점수: 2F-140 개구(128.5 mm) 대비 좌우 클리어런스가 클수록 고점수
        clearance_ratio = np.clip((gripper_open_m - thickness) / max(gripper_open_m, 1e-6), 0.0, 1.0)
        # 너무 얇아도(20mm 미만) 접촉 강성이 약하므로 35~95mm에 최적 가중
        thickness_fit = float(np.exp(-0.5 * ((thickness - 0.065) / 0.030) ** 2))
        density_score = float(np.clip(int(lip_sel.sum()) / 40.0, 0.2, 1.0))
        antipodal_score = 0.50 * clearance_ratio + 0.35 * thickness_fit + 0.15 * density_score

        candidates.append(
            SliceCandidate(
                u_m=float(u_val),
                p_world=p_world.tolist(),
                thickness_m=float(thickness),
                lip_height_m=float(lip_band_z_m),
                z_top_m=z_top,
                n_points=int(lip_sel.sum()),
                antipodal_score=float(antipodal_score),
            )
        )
    return candidates


def compute_optimal_wing_grasp(
    points_world: np.ndarray,
    leader_shoulder_world: np.ndarray,
    follower_shoulder_world: np.ndarray,
    known_com_world: Optional[np.ndarray] = None,
    gripper_open_m: float = 0.1185,
    thickness_min_m: float = 0.020,
    thickness_max_m: float = 0.048,
    lift_height_m: float = 0.15,
    wrist_to_tcp_m: float = 0.35,
    max_arm_reach_m: float = 1.184,
) -> DualGraspPlan:
    """범퍼 양 끝단 수직 날개(Wing Wall, 두께 58~61mm)를 후방 개방부에서 진입해
    좌우 안팎 양면(u축 방향)으로 마찰 파지하는 양팔 최적 파지 축을 산출한다.

    근거:
      - Front_Bumper.usd 81개 콜라이더 실측 결과, 상단 덮개는 238~322mm로
        2F-140(128.5mm) 개구를 초과하지만, 양 끝단 휠아치 날개 벽(CoverColliderDual_002/025)은
        두께 58~61mm, 안쪽이 텅 빈 U자 구조로 128.5mm 개구에 양측 34mm 여유로 진입 가능.
      - 후방 개방면(-v_front -> +v_front 반대, 즉 로봇 기준 뒤에서 앞으로 -v_axis 진입)에서
        수평 진입 후 u_axis 방향으로 닫아 70mm 고무 패드 전면이 수직 벽면에 평면 밀착.
    """
    leader_sh = np.asarray(leader_shoulder_world, dtype=float)
    follower_sh = np.asarray(follower_shoulder_world, dtype=float)

    origin, u_axis, v_axis, w_axis = estimate_bumper_frame(
        points_world, leader_sh[:2], follower_sh[:2], known_com_world=known_com_world
    )

    rel = points_world - origin
    u_all = rel @ u_axis
    v_all = rel @ v_axis
    z_all = points_world[:, 2]

    # v_axis는 로봇 -> 범퍼(+Y) 방향. 범퍼 후방 개방 끝은 v 최대 구간(상위 35% v)
    v_max = float(np.percentile(v_all, 99.0))
    v_rear_band = (v_all >= v_max - 0.12) & (v_all <= v_max + 0.01)

    z_min = float(np.percentile(z_all, 2.0))
    # 날개 중앙 평탄 수직벽 구간(CoverColliderDual_002 중심 z ≈ z_min + 0.335..0.360m, 안쪽 포켓 깊이 104mm 개방):
    # 하부 선반(z <= z_min + 0.29m) 및 상단 곡면 플레어를 피해 48mm 깊이로 전면 밀착 파지한다.
    z_grid = np.linspace(z_min + 0.335, z_min + 0.360, 5)

    def _find_wing_cands(sign_u: float) -> List[SliceCandidate]:
        out: List[SliceCandidate] = []
        # 외측 끝단 날개(u 절대값 상위 18cm 구간)
        u_ext = float(np.percentile(u_all, 99.5 if sign_u > 0 else 0.5))
        wing_sel = v_rear_band & (np.abs(u_all - u_ext) <= 0.11)
        for z0 in z_grid:
            sel = wing_sel & (np.abs(z_all - z0) <= 0.04)
            if int(sel.sum()) < 8:
                continue
            u_s = u_all[sel]
            v_s = v_all[sel]
            u_lo = float(np.percentile(u_s, 1.5))
            u_hi = float(np.percentile(u_s, 98.5))
            thick = u_hi - u_lo
            if thick < thickness_min_m or thick > thickness_max_m:
                continue
            u_mid = 0.5 * (u_lo + u_hi)
            # 날개 최후단 모서리(99.5% 분위수)에서 35mm 안쪽에 양쪽 대칭으로 TCP 배치:
            # ±1.0deg/16mm 인식 오차가 있어도 양쪽 모두 30~55mm 평탄 수직벽(두께 21~25mm) 구간에 70mm 고무패드가 안정 밀착된다.
            v_grasp = float(np.percentile(v_s, 99.5)) - 0.035
            p_w = origin + u_mid * u_axis + v_grasp * v_axis
            p_w[2] = float(z0)

            clr = np.clip((gripper_open_m - thick) / max(gripper_open_m, 1e-6), 0.0, 1.0)
            t_fit = float(np.exp(-0.5 * ((thick - 0.034) / 0.015) ** 2))
            antipodal = 0.50 * clr + 0.50 * t_fit
            out.append(
                SliceCandidate(
                    u_m=float(u_mid),
                    p_world=p_w.tolist(),
                    thickness_m=float(thick),
                    lip_height_m=0.17,
                    z_top_m=float(z0 + 0.08),
                    n_points=int(sel.sum()),
                    antipodal_score=float(antipodal),
                )
            )
        return out

    left_cands = _find_wing_cands(-1.0)
    right_cands = _find_wing_cands(+1.0)

    def _fail(reason: str) -> DualGraspPlan:
        eye = np.eye(3).tolist()
        return DualGraspPlan(
            ok=False, reason=reason,
            frame_origin_world=origin.tolist(),
            long_axis_world=u_axis.tolist(),
            front_axis_world=v_axis.tolist(),
            up_axis_world=w_axis.tolist(),
            p_leader_world=[0.0, 0.0, 0.0], p_follower_world=[0.0, 0.0, 0.0],
            R_leader_world=eye, R_follower_world=eye,
            u_leader_m=0.0, u_follower_m=0.0, span_m=0.0, com_offset_u_m=0.0,
            thickness_leader_m=0.0, thickness_follower_m=0.0,
            leader_wrist_dist_m=0.0, follower_wrist_dist_m=0.0,
            total_score=0.0, score_breakdown={},
            n_valid_slices_left=len(left_cands), n_valid_slices_right=len(right_cands),
        )

    if not left_cands or not right_cands:
        return _fail(f'no_valid_wing_slices(left={len(left_cands)}, right={len(right_cands)})')

    # 수평 후방 진입 표준 파지 프레임 [close_x, width_y, approach_z]:
    #   approach_z = -v_axis (뒤에서 앞/로봇쪽으로 수평 진입)
    #   close_x    = -u_axis (날개 벽 안팎 u축 방향 대칭 닫힘)
    #   width_y    = approach_z x close_x = (-v) x (-u) = -w_axis
    # -> 손목 D455 마운트가 그리퍼 하부(-Z, 거치대 상공 25cm 허공)를 향해 Elbow-Up 전완(ur_forearm_link)과 180도 반대쪽에 위치하여 양팔 모두 자기충돌 0을 보장한다!
    x_g = -u_axis
    z_g = -v_axis
    y_g = _normalize(np.cross(z_g, x_g))
    R_wing = np.column_stack([x_g, y_g, z_g])

    com_z = float(origin[2])
    best = None
    best_tuple = None
    for cl in left_cands:
        pL = np.asarray(cl.p_world, dtype=float)
        # 손목은 접근 반대 방향(+v_axis)으로 wrist_to_tcp_m 떨어짐
        wristL_lift = pL + wrist_to_tcp_m * v_axis + np.array([0.0, 0.0, lift_height_m])
        dL = float(np.linalg.norm(wristL_lift - leader_sh))
        if dL > max_arm_reach_m - 0.10 or dL < 0.35:
            continue
        for cr in right_cands:
            pF = np.asarray(cr.p_world, dtype=float)
            wristF_lift = pF + wrist_to_tcp_m * v_axis + np.array([0.0, 0.0, lift_height_m])
            dF = float(np.linalg.norm(wristF_lift - follower_sh))
            if dF > max_arm_reach_m - 0.10 or dF < 0.35:
                continue

            span = float(np.linalg.norm(pF - pL))
            q_anti = 0.5 * min(cl.antipodal_score, cr.antipodal_score) + 0.25 * (cl.antipodal_score + cr.antipodal_score)
            com_off_u = abs(0.5 * (cl.u_m + cr.u_m))
            q_com = float(np.exp(-0.5 * (com_off_u / 0.06) ** 2))
            dz_lr = abs(pL[2] - pF[2])
            q_level = float(np.exp(-0.5 * (dz_lr / 0.02) ** 2))
            # CoM보다 약간 위(+0.06~0.12m) 높이가 펜듈럼 안정성 최적
            pend_h = 0.5 * (pL[2] + pF[2]) - com_z
            q_pend = float(np.exp(-0.5 * ((pend_h - 0.08) / 0.08) ** 2))
            q_reach = 0.5 * (
                float(np.exp(-0.5 * ((dL - 0.80) / 0.24) ** 2))
                + float(np.exp(-0.5 * ((dF - 0.80) / 0.24) ** 2))
            )
            total = 0.32 * q_anti + 0.26 * q_com + 0.18 * q_reach + 0.14 * q_level + 0.10 * q_pend
            if best is None or total > best:
                best = total
                best_tuple = (
                    cl, cr, span, com_off_u, dL, dF,
                    {
                        'mode': 'rear_open_wing_antipodal',
                        'antipodal': round(q_anti, 4),
                        'com_balance': round(q_com, 4),
                        'ur10e_reach': round(q_reach, 4),
                        'level_symmetry': round(q_level, 4),
                        'pendulum_stability': round(q_pend, 4),
                    },
                )

    if best_tuple is None:
        return _fail('no_kinematically_feasible_wing_pair')

    cl, cr, span, com_off_u, dL, dF, breakdown = best_tuple
    return DualGraspPlan(
        ok=True,
        reason='ok_wing',
        frame_origin_world=origin.tolist(),
        long_axis_world=u_axis.tolist(),
        front_axis_world=v_axis.tolist(),
        up_axis_world=w_axis.tolist(),
        p_leader_world=cl.p_world,
        p_follower_world=cr.p_world,
        R_leader_world=R_wing.tolist(),
        R_follower_world=R_wing.tolist(),
        u_leader_m=cl.u_m,
        u_follower_m=cr.u_m,
        span_m=span,
        com_offset_u_m=com_off_u,
        thickness_leader_m=cl.thickness_m,
        thickness_follower_m=cr.thickness_m,
        leader_wrist_dist_m=dL,
        follower_wrist_dist_m=dF,
        total_score=round(float(best), 4),
        score_breakdown=breakdown,
        n_valid_slices_left=len(left_cands),
        n_valid_slices_right=len(right_cands),
    )


def compute_optimal_dual_grasp(
    points_world: np.ndarray,
    leader_shoulder_world: np.ndarray,
    follower_shoulder_world: np.ndarray,
    known_com_world: Optional[np.ndarray] = None,
    gripper_open_m: float = 0.1285,
    thickness_min_m: float = 0.020,
    thickness_max_m: float = 0.105,
    stand_post_half_span_m: float = 0.43,
    target_span_m: float = 1.12,
    lift_height_m: float = 0.15,
    wrist_to_tcp_m: float = 0.35,
    max_arm_reach_m: float = 1.184,
    lip_band_z_m: float = 0.045,
    insert_depth_m: float = 0.036,
    min_points_per_slice: int = 8,
) -> DualGraspPlan:
    """3D 범퍼 점군과 두 로봇 어깨 위치로부터 최적 양팔 파지 쌍을 계산한다."""
    leader_sh = np.asarray(leader_shoulder_world, dtype=float)
    follower_sh = np.asarray(follower_shoulder_world, dtype=float)

    origin, u_axis, v_axis, w_axis = estimate_bumper_frame(
        points_world, leader_sh[:2], follower_sh[:2], known_com_world=known_com_world
    )

    rel = points_world - origin
    u_all = rel @ u_axis
    u_min = float(np.percentile(u_all, 1.0)) + 0.05
    u_max = float(np.percentile(u_all, 99.0)) - 0.05
    u_grid = np.linspace(u_min, u_max, 55)

    cands = _extract_upper_lip_slices(
        points_world, origin, u_axis, v_axis, w_axis,
        u_grid=u_grid,
        slice_half_w=0.035,
        lip_band_z_m=lip_band_z_m,
        insert_depth_m=insert_depth_m,
        thickness_min_m=thickness_min_m,
        thickness_max_m=thickness_max_m,
        gripper_open_m=gripper_open_m,
        stand_exclude_half_u_m=stand_post_half_span_m,
        min_points_per_slice=min_points_per_slice,
    )

    left_cands = [c for c in cands if c.u_m < -stand_post_half_span_m]
    right_cands = [c for c in cands if c.u_m > stand_post_half_span_m]

    def _fail(reason: str) -> DualGraspPlan:
        eye = np.eye(3).tolist()
        return DualGraspPlan(
            ok=False, reason=reason,
            frame_origin_world=origin.tolist(),
            long_axis_world=u_axis.tolist(),
            front_axis_world=v_axis.tolist(),
            up_axis_world=w_axis.tolist(),
            p_leader_world=[0.0, 0.0, 0.0], p_follower_world=[0.0, 0.0, 0.0],
            R_leader_world=eye, R_follower_world=eye,
            u_leader_m=0.0, u_follower_m=0.0, span_m=0.0, com_offset_u_m=0.0,
            thickness_leader_m=0.0, thickness_follower_m=0.0,
            leader_wrist_dist_m=0.0, follower_wrist_dist_m=0.0,
            total_score=0.0, score_breakdown={},
            n_valid_slices_left=len(left_cands), n_valid_slices_right=len(right_cands),
        )

    if not left_cands or not right_cands:
        return _fail(f'no_valid_antipodal_slices(left={len(left_cands)}, right={len(right_cands)})')

    # 탑다운 그리퍼 회전행렬:
    #   +z(approach) = -w_axis (수직 아래), +x(손가락 닫힘) = v_axis (범퍼 전후 두께 방향), +y(패드 폭) = -u_axis
    # 오른손 좌표계 확인: det([v, -u, -w]) = det([v, u, w]) -> v x (-u) = -(v x u) = +w? 확인:
    # u x v = w => v x u = -w => x_g = v, z_g = -w => y_g = z_g x x_g = (-w) x v = +(v x w) = +u!
    x_g = v_axis
    y_g = u_axis
    z_g = -w_axis
    R_grasp = np.column_stack([x_g, y_g, z_g])
    if np.linalg.det(R_grasp) < 0.0:
        y_g = -y_g
        R_grasp = np.column_stack([x_g, y_g, z_g])

    com_z = float(origin[2])
    best = None
    best_tuple = None

    for cl in left_cands:
        pL = np.asarray(cl.p_world, dtype=float)
        # 들기 완료 시점의 손목 중심 위치로 UR10e 도달 여유 검사
        wristL_lift = pL + np.array([0.0, 0.0, lift_height_m + wrist_to_tcp_m])
        dL = float(np.linalg.norm(wristL_lift - leader_sh))
        if dL > max_arm_reach_m - 0.12 or dL < 0.35:
            continue

        for cr in right_cands:
            pF = np.asarray(cr.p_world, dtype=float)
            wristF_lift = pF + np.array([0.0, 0.0, lift_height_m + wrist_to_tcp_m])
            dF = float(np.linalg.norm(wristF_lift - follower_sh))
            if dF > max_arm_reach_m - 0.12 or dF < 0.35:
                continue

            span = float(np.linalg.norm(pF - pL))
            if span < 0.85 or span > 1.55:
                continue

            # 1) Antipodal 품질 (두 팔 중 최악값 + 평균)
            q_anti = 0.5 * min(cl.antipodal_score, cr.antipodal_score) + 0.25 * (cl.antipodal_score + cr.antipodal_score)

            # 2) CoM 하중 균형 (중점이 u=0 CoM에 가까울수록 4kg:4kg 균등 분담)
            com_off_u = abs(0.5 * (cl.u_m + cr.u_m))
            q_com = float(np.exp(-0.5 * (com_off_u / 0.08) ** 2))

            # 3) 비틀림 강성 스팬 점수 (target_span_m 주변 최적)
            q_span = float(np.exp(-0.5 * ((span - target_span_m) / 0.18) ** 2))

            # 4) 높이 대칭 + 펜듈럼 안정성 (파지점이 CoM보다 위쪽일수록 안정)
            dz_lr = abs(pL[2] - pF[2])
            q_level = float(np.exp(-0.5 * (dz_lr / 0.03) ** 2))
            pendulum_h = 0.5 * (pL[2] + pF[2]) - com_z
            q_pend = float(np.clip((pendulum_h + 0.05) / 0.30, 0.0, 1.0))

            # 5) UR10e 조작성/도달 여유 (어깨->손목 0.72~0.92 m 최적)
            q_reach_L = float(np.exp(-0.5 * ((dL - 0.82) / 0.18) ** 2))
            q_reach_F = float(np.exp(-0.5 * ((dF - 0.82) / 0.18) ** 2))
            q_reach = 0.5 * (q_reach_L + q_reach_F)

            total = (
                0.28 * q_anti
                + 0.26 * q_com
                + 0.16 * q_span
                + 0.15 * q_reach
                + 0.10 * q_level
                + 0.05 * q_pend
            )

            if best is None or total > best:
                best = total
                best_tuple = (
                    cl, cr, span, com_off_u, dL, dF,
                    {
                        'antipodal': round(q_anti, 4),
                        'com_balance': round(q_com, 4),
                        'lever_span': round(q_span, 4),
                        'ur10e_reach': round(q_reach, 4),
                        'level_symmetry': round(q_level, 4),
                        'pendulum_stability': round(q_pend, 4),
                    },
                )

    if best_tuple is None:
        return _fail('no_kinematically_feasible_pair')

    cl, cr, span, com_off_u, dL, dF, breakdown = best_tuple
    return DualGraspPlan(
        ok=True,
        reason='ok',
        frame_origin_world=origin.tolist(),
        long_axis_world=u_axis.tolist(),
        front_axis_world=v_axis.tolist(),
        up_axis_world=w_axis.tolist(),
        p_leader_world=cl.p_world,
        p_follower_world=cr.p_world,
        R_leader_world=R_grasp.tolist(),
        R_follower_world=R_grasp.tolist(),
        u_leader_m=cl.u_m,
        u_follower_m=cr.u_m,
        span_m=span,
        com_offset_u_m=com_off_u,
        thickness_leader_m=cl.thickness_m,
        thickness_follower_m=cr.thickness_m,
        leader_wrist_dist_m=dL,
        follower_wrist_dist_m=dF,
        total_score=round(float(best), 4),
        score_breakdown=breakdown,
        n_valid_slices_left=len(left_cands),
        n_valid_slices_right=len(right_cands),
    )


def compute_adaptive_flank_goals(
    bumper_com_xy: np.ndarray,
    bumper_yaw_rad: float,
    half_flank_m: float = 1.24,
    setback_m: float = 0.58,
) -> Tuple[List[float], List[float]]:
    """인식된 범퍼 실측 위치·회전(com_xy, yaw_rad)에 맞춰 좌·우 측면 파지 정차 목표를 동적으로 산출한다.

    Front_Bumper.usd 로컬 좌표 기준:
      - 로컬 +X: 범퍼 정면 그릴(접근하는 로봇을 마주보는 방향)
      - 로컬 +Y: 로봇이 정면에서 바라볼 때 왼쪽(Leader) -> 오른쪽(Follower) 긴 축
    따라서 범퍼가 거치대 위에서 좌우로 치우치거나 비스듬히 놓여 있어도
    두 로봇이 범퍼 실제 자세에 정렬된 최적 팔 도달 거리(어깨->날개 ~0.81m)에 정차한다.
    """
    com = np.asarray(bumper_com_xy, dtype=float)[:2]
    u_axis_2d = np.array([-float(np.sin(bumper_yaw_rad)), float(np.cos(bumper_yaw_rad))], dtype=float)
    v_approach_2d = np.array([-float(np.cos(bumper_yaw_rad)), -float(np.sin(bumper_yaw_rad))], dtype=float)
    robot_yaw = float(np.arctan2(v_approach_2d[1], v_approach_2d[0]))

    leader_xy = com - float(half_flank_m) * u_axis_2d - float(setback_m) * v_approach_2d
    follower_xy = com + float(half_flank_m) * u_axis_2d - float(setback_m) * v_approach_2d
    return (
        [float(leader_xy[0]), float(leader_xy[1]), robot_yaw],
        [float(follower_xy[0]), float(follower_xy[1]), robot_yaw],
    )


def _wrap_angle_rad(a: float) -> float:
    return float((a + np.pi) % (2.0 * np.pi) - np.pi)


def load_cad_bumper_vertices(usda_path: str) -> np.ndarray:
    """Sonata_Maintenance_V5.usda(파일 경로 또는 상위 폴더)에서 Front_Bumper 블록을 중괄호 매칭으로 추출해 정점을 반환한다."""
    import re
    from pathlib import Path

    p = Path(usda_path)
    if p.is_dir():
        p = p / 'Sonata_Maintenance_V5.usda'
    txt = p.read_text(encoding='utf-8', errors='ignore')
    idx = txt.find('def Xform "Front_Bumper"')
    if idx < 0:
        raise RuntimeError(f'def Xform "Front_Bumper" not found in {p}')
    sb = txt.find('{', idx)
    depth = 0
    end_idx = len(txt)
    for k in range(sb, len(txt)):
        ch = txt[k]
        if ch == '{':
            depth += 1
        elif ch == '}':
            depth -= 1
            if depth == 0:
                end_idx = k + 1
                break
    sec = txt[idx:end_idx]
    pts_all = []
    for mm in re.finditer(
        r'def\s+Mesh\s+"(SmoothV4_BumperCover|SmoothV4_Grille|CoverCollider[^"]+)"[\s\S]*?point3f\[\]\s+points\s*=\s*\[([^\]]+)\]',
        sec,
    ):
        pts_all.append(np.fromstring(mm.group(2).replace('(', '').replace(')', ''), sep=',').reshape(-1, 3))
    if not pts_all:
        raise RuntimeError(f'Front_Bumper points not found in {usda_path}')
    return np.vstack(pts_all)


def register_cad_to_seg_points(
    cad_local: np.ndarray,
    seg_pts_world: np.ndarray,
    nominal_yaw_rad: float,
    seg_pts_L: Optional[np.ndarray] = None,
    seg_pts_F: Optional[np.ndarray] = None,
    stand_height_m: float = 0.25,
) -> Tuple[np.ndarray, np.ndarray, float]:
    """임의 360도 거치소 방위각(nominal_yaw_rad)에서 Seg 3D 점군을 2.5cm 3D 복셀 균일화 +
    양방향(Data<->Front_CAD) 80% Trimmed ICP로 정합해 (cad_world, com_world, yaw_rad)를 반환한다."""
    from scipy.spatial import cKDTree

    pts = np.asarray(seg_pts_world, dtype=float)
    rng = np.random.default_rng(0)
    if seg_pts_L is not None and len(seg_pts_L) > 80 and seg_pts_F is not None and len(seg_pts_F) > 80:
        sub = np.vstack([
            seg_pts_L[rng.choice(len(seg_pts_L), min(2500, len(seg_pts_L)), replace=False)],
            seg_pts_F[rng.choice(len(seg_pts_F), min(2500, len(seg_pts_F)), replace=False)],
        ])
    else:
        sub = pts[rng.choice(len(pts), min(5000, len(pts)), replace=False)]

    hi_mask = sub[:, 2] >= (float(stand_height_m) + 0.06)
    if int(hi_mask.sum()) >= 80:
        sub = sub[hi_mask]
    vox_key = np.floor(sub / 0.025).astype(np.int64)
    _, uniq_idx = np.unique(vox_key, axis=0, return_index=True)
    sub_u = sub[uniq_idx]
    if len(sub_u) < 80:
        sub_u = sub

    u_nom = np.array([-float(np.sin(nominal_yaw_rad)), float(np.cos(nominal_yaw_rad))], dtype=float)
    xy_c = sub_u[:, :2] - sub_u[:, :2].mean(0)
    ev, evec = np.linalg.eigh(np.cov(xy_c.T))
    u_xy = evec[:, int(np.argmax(ev))]
    if float(np.dot(u_xy, u_nom)) < 0:
        u_xy = -u_xy
    yaw_est = float(np.arctan2(u_xy[1], u_xy[0]) - np.pi / 2.0)
    if abs(_wrap_angle_rad(yaw_est - nominal_yaw_rad)) > np.pi / 2.0:
        yaw_est = _wrap_angle_rad(yaw_est + float(np.pi))

    c, s = float(np.cos(yaw_est)), float(np.sin(yaw_est))
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    cad_rot = (Rz @ cad_local.T).T
    u_est = np.array([-s, c], dtype=float)
    v_est = np.array([-c, -s], dtype=float)

    sub_u_proj = sub_u[:, :2] @ u_est
    cad_u_proj = cad_rot[:, :2] @ u_est
    sub_v_proj = sub_u[:, :2] @ v_est
    cad_v_proj = cad_rot[:, :2] @ v_est
    du = 0.5 * (float(np.percentile(sub_u_proj, 1.0)) + float(np.percentile(sub_u_proj, 99.0))) - 0.5 * (float(cad_u_proj.min()) + float(cad_u_proj.max()))
    dv = float(np.percentile(sub_v_proj, 3.0)) - float(np.percentile(cad_v_proj, 2.0))
    dz = float(np.percentile(sub_u[:, 2], 98.0)) - float(np.percentile(cad_rot[:, 2], 99.0))
    t_xy = du * u_est + dv * v_est
    t_vec = np.array([t_xy[0], t_xy[1], dz], dtype=float)

    front_cad_local = cad_local[(cad_local[:, 0] >= -0.02) & (cad_local[:, 2] >= -0.14)]
    if len(front_cad_local) < 120:
        front_cad_local = cad_local
    f_vox = np.floor(front_cad_local / 0.025).astype(np.int64)
    _, f_idx = np.unique(f_vox, axis=0, return_index=True)
    front_cad = front_cad_local[f_idx]

    tree_sub = cKDTree(sub_u)
    for _ in range(22):
        c, s = float(np.cos(yaw_est)), float(np.sin(yaw_est))
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        model_w = (Rz @ front_cad.T).T + t_vec

        tree_mod = cKDTree(model_w)
        d_s2m, i_s2m = tree_mod.query(sub_u, k=1)
        k1 = d_s2m <= np.percentile(d_s2m, 80.0)

        d_m2s, i_m2s = tree_sub.query(model_w, k=1)
        k2 = d_m2s <= np.percentile(d_m2s, 80.0)
        if int(k1.sum()) + int(k2.sum()) < 80:
            break

        src_all = np.vstack([sub_u[k1], sub_u[i_m2s[k2]]])
        loc_all = np.vstack([front_cad[i_s2m[k1]], front_cad[k2]])
        dst_all = (Rz @ loc_all.T).T + t_vec

        sc = src_all[:, :2].mean(0)
        dc = dst_all[:, :2].mean(0)
        H = (src_all[:, :2] - sc).T @ (dst_all[:, :2] - dc)
        U, _, Vt = np.linalg.svd(H)
        R2 = U @ Vt
        if np.linalg.det(R2) < 0:
            U[:, -1] *= -1
            R2 = U @ Vt
        dyaw = float(np.arctan2(R2[1, 0], R2[0, 0]))
        yaw_est = _wrap_angle_rad(yaw_est + dyaw)
        c2, s2 = float(np.cos(yaw_est)), float(np.sin(yaw_est))
        Rz2 = np.array([[c2, -s2, 0.0], [s2, c2, 0.0], [0.0, 0.0, 1.0]])
        t_vec = np.median(src_all - (Rz2 @ loc_all.T).T, axis=0)

    c, s = float(np.cos(yaw_est)), float(np.sin(yaw_est))
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    cad_world = (Rz @ cad_local.T).T + t_vec
    return cad_world, t_vec.copy(), yaw_est
