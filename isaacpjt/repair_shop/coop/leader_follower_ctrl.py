"""Leader-Follower 동반 주행 정차, 동기화 대형 운반 및 폐쇄 사슬 협동 운동 제어기.

1. MecanumFormationDriver:
   Ridgeback 메카넘 휠 기구학 행렬(robot1_wheel_kinematics_initial.yaml 실측값)로
   Leader/Follower 두 베이스를 범퍼 거치대 앞 정차 슬롯까지 충돌 없이 주행·정차시킨다.
2. LeaderFollowerCoordinator:
   주인공(Leader)이 목표 물체 궤적(상승/운반/하강)을 주도하고,
   보조(Follower)는 매 스텝 Leader 실측 FK 자세(p_L_meas, R_L_meas)와
   초기 상대 변환(T_L_to_F)으로 폐쇄 사슬 목표를 실시간 생성한다.
   이때 손목 중력 처짐(Roll/Pitch)의 긴 레버암 증폭을 차단해 수평을 유지하고,
   비등방성 어드미턴스(Z 고강성 · 수평 XY 순응 LPF)로 양팔 내력을 흡수한다.
3. FormationTransportController:
   [Leader — 대형 부품 — Follower] 폐쇄 사슬 대형이 부품을 실제 마찰로 든 채
   후진 이탈 · 평행 이동 · 물체 중심 회전 · 수령 거치대 진입을 수행할 때,
   강체 대형 피드포워드 속도 + 비례 피드백 + 차체 간격 상호 결합 제어로 두 메카넘 베이스를 동기화하고,
   실측 양 베이스 기준점으로부터 Leader 팔 목표를 생성한다.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np


# robotics/repair_navigation/params/robot1_wheel_kinematics_initial.yaml 기준
RIDGEBACK_WHEEL_NAMES = (
    'front_left_wheel',
    'front_right_wheel',
    'rear_left_wheel',
    'rear_right_wheel',
)
RIDGEBACK_WHEEL_MATRIX = np.array(
    [
        [13.175230566534916, -13.175230566534914, -7.832674640911842],
        [13.175230566534916,  13.175230566534914,  7.832674640911842],
        [13.175230566534916,  13.175230566534914, -7.832674640911830],
        [13.175230566534916, -13.175230566534914,  7.832674640911853],
    ],
    dtype=float,
)


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rot2(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]], dtype=float)


def rot3_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def min_jerk(s: float) -> float:
    s = float(np.clip(s, 0.0, 1.0))
    return 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5


def min_jerk_vel(s: float, duration_s: float) -> float:
    """min_jerk(t/T)의 시간 미분 ds/dt (시작·종료 시점 속도·가속도 0)."""
    s = float(np.clip(s, 0.0, 1.0))
    T = max(float(duration_s), 1e-4)
    return (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4) / T


def ramp_cruise_profile(t: float, duration_s: float, ramp_s: float) -> Tuple[float, float]:
    """코사인 가감속 + 정속 구간 진행률 (s, ds/dt).

    min-jerk 는 긴 구간에서 출발·정지가 수십 초로 늘어나 사실상 정지 상태로 물체를 오래 들고 있게 된다.
    이 프로파일은 가감속을 ramp_s 초로 고정하고 나머지는 정속으로 이동한다(시작·끝 속도 0, 가속도 연속).
    """
    T = max(float(duration_s), 1e-4)
    ta = float(np.clip(ramp_s, 1e-4, 0.5 * T))
    t = float(np.clip(t, 0.0, T))
    v = 1.0 / (T - ta)                       # 정속 구간 진행률 속도 (전체 = v*(T-ta) = 1)

    def ramp_dist(tt):
        return v * (0.5 * tt - ta / (2.0 * math.pi) * math.sin(math.pi * tt / ta))

    if t < ta:
        return ramp_dist(t), v * 0.5 * (1.0 - math.cos(math.pi * t / ta))
    if t > T - ta:
        tr = T - t
        return 1.0 - ramp_dist(tr), v * 0.5 * (1.0 - math.cos(math.pi * tr / ta))
    return ramp_dist(ta) + v * (t - ta), v


def twist_to_wheel_rates(vx_body: float, vy_body: float, wz_body: float) -> np.ndarray:
    """차체 좌표계 속도 [vx, vy, wz] -> 4개 메카넘 바퀴 각속도(rad/s)."""
    return RIDGEBACK_WHEEL_MATRIX @ np.array([vx_body, vy_body, wz_body], dtype=float)


def world_vel_to_wheel_rates(
    v_world_xy: np.ndarray,
    wz_world: float,
    cur_yaw: float,
    v_max: float = 0.40,
    w_max: float = 0.42,
) -> np.ndarray:
    """월드 평면 속도 (vx_w, vy_w, wz) -> 차체 로컬 변환 및 속도 포화 후 4륜 각속도(rad/s)."""
    c, s = math.cos(cur_yaw), math.sin(cur_yaw)
    vx_b = c * float(v_world_xy[0]) + s * float(v_world_xy[1])
    vy_b = -s * float(v_world_xy[0]) + c * float(v_world_xy[1])
    spd = math.hypot(vx_b, vy_b)
    if spd > v_max:
        scale = v_max / spd
        vx_b *= scale
        vy_b *= scale
    wz_b = float(np.clip(wz_world, -w_max, w_max))
    return twist_to_wheel_rates(vx_b, vy_b, wz_b)


def _default_mecanum_params() -> Tuple[float, float, float]:
    try:
        from shop_config import load_motion
        md = (load_motion().get('mecanum_drive') or {})
        return (float(md.get('kp_xy', 0.95)), float(md.get('kp_yaw', 1.40)), float(md.get('min_speed_mps', 0.135)))
    except Exception:  # noqa: BLE001
        return (0.95, 1.40, 0.135)


class MecanumFormationDriver:
    """단일 Ridgeback 베이스를 목표 (x, y, yaw)로 구동하는 포화 비례 제어기 (60Hz 정지마찰 데드존 보상 포함)."""

    def __init__(
        self,
        goal_xy: Tuple[float, float],
        goal_yaw: float,
        kp_xy: float = None,
        kp_yaw: float = None,
        v_max: float = 0.35,
        w_max: float = 0.45,
        pos_tol_m: float = 0.025,
        yaw_tol_rad: float = math.radians(2.5),
        min_speed_mps: float = None,
    ):
        d_kxy, d_kyaw, d_vmin = _default_mecanum_params()
        self.goal_xy = np.asarray(goal_xy, dtype=float)
        self.goal_yaw = float(goal_yaw)
        self.kp_xy = float(d_kxy if kp_xy is None else kp_xy)
        self.kp_yaw = float(d_kyaw if kp_yaw is None else kp_yaw)
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.pos_tol_m = float(pos_tol_m)
        self.yaw_tol_rad = float(yaw_tol_rad)
        self.min_speed_mps = float(d_vmin if min_speed_mps is None else min_speed_mps)

    def compute(self, cur_xy: np.ndarray, cur_yaw: float) -> Tuple[np.ndarray, bool, float, float]:
        """현재 (x, y, yaw)에서 바퀴 목표 각속도(rad/s)와 도착 여부를 반환한다."""
        cur_xy = np.asarray(cur_xy, dtype=float)
        err_w = self.goal_xy - cur_xy
        pos_err = float(np.linalg.norm(err_w))
        yaw_err = wrap_angle(self.goal_yaw - float(cur_yaw))

        if pos_err <= self.pos_tol_m and abs(yaw_err) <= self.yaw_tol_rad:
            return np.zeros(4, dtype=float), True, pos_err, yaw_err

        v_w = self.kp_xy * err_w
        if pos_err > self.pos_tol_m and self.min_speed_mps > 0.0:
            v_mag = float(np.linalg.norm(v_w))
            if v_mag > 1e-9:
                # 60Hz 메카넘 횡방향 롤러 정지마찰 임계값(실측 ≈0.084 m/s) 아래로 감쇠하면 멈추므로
                # 허용 오차(pos_tol_m) 진입 직전까지 최소 속도(0.135 m/s = 스텝당 2.2mm)를 유지한다.
                v_floor = min(self.v_max, self.min_speed_mps)
                if v_mag < v_floor:
                    v_w = v_w * (v_floor / v_mag)
        wz = self.kp_yaw * yaw_err
        if abs(yaw_err) > self.yaw_tol_rad and 0.0 < abs(wz) < min(self.w_max, 0.10):
            wz = math.copysign(min(self.w_max, 0.10), wz)
        wheels = world_vel_to_wheel_rates(v_w, wz, float(cur_yaw), v_max=self.v_max, w_max=self.w_max)
        return wheels, False, pos_err, yaw_err


@dataclass
class AdmittanceConfig:
    enabled: bool = True
    kp_xy: float = 0.35          # 수평 상대 오차 순응 게인
    lpf_alpha: float = 0.12      # 저역 통과 필터 계수 (진동 방지)
    max_comp_xy_m: float = 0.015 # 수평 보정 포화 상한 (±15 mm)
    stiff_z: bool = True         # Z축 침몰 방지 (수직 오차는 순응 보정 안 함)


class LeaderFollowerCoordinator:
    """실시간 Leader 실측 FK 기반 Follower 폐쇄 사슬 목표 생성기 + 비등방성 어드미턴스."""

    def __init__(self, adm_cfg: Optional[AdmittanceConfig] = None):
        self.adm = adm_cfg or AdmittanceConfig()
        self.locked = False
        self.p_rel_in_L = np.zeros(3, dtype=float)
        self.R_rel_L_to_F = np.eye(3, dtype=float)
        self.p_L_start = np.zeros(3, dtype=float)
        self.R_L_start = np.eye(3, dtype=float)
        self.adm_offset_w = np.zeros(3, dtype=float)

    def lock_grasp_relation(
        self,
        p_L_meas: np.ndarray,
        R_L_meas: np.ndarray,
        p_F_meas: np.ndarray,
        R_F_meas: np.ndarray,
    ) -> dict:
        """양쪽 그리퍼 파지 완료 시점의 실측 상대 변환 T_{L->F}(0)를 고정한다."""
        p_L = np.asarray(p_L_meas, dtype=float)
        R_L = np.asarray(R_L_meas, dtype=float)
        p_F = np.asarray(p_F_meas, dtype=float)
        R_F = np.asarray(R_F_meas, dtype=float)

        self.p_L_start = p_L.copy()
        self.R_L_start = R_L.copy()
        self.p_rel_in_L = R_L.T @ (p_F - p_L)
        self.R_rel_L_to_F = R_L.T @ R_F
        self.adm_offset_w = np.zeros(3, dtype=float)
        self.locked = True
        return {
            'initial_span_m': float(np.linalg.norm(p_F - p_L)),
            'p_rel_in_L': self.p_rel_in_L.tolist(),
        }

    def leader_lift_target(self, s_progress: float, lift_dz: float) -> Tuple[np.ndarray, np.ndarray]:
        """Leader의 min-jerk 수직 들기 목표 자세."""
        if not self.locked:
            raise RuntimeError('Call lock_grasp_relation() before computing lift targets')
        p_des = self.p_L_start + np.array([0.0, 0.0, lift_dz * min_jerk(s_progress)], dtype=float)
        return p_des, self.R_L_start.copy()

    def follower_target_from_leader(
        self,
        p_L_meas: np.ndarray,
        R_L_meas: np.ndarray,
        p_F_meas: np.ndarray,
        dtheta_override: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, dict]:
        """Leader 실측 FK로부터 Follower 폐쇄 사슬 목표 (p_F_des, R_F_des)를 계산한다."""
        if not self.locked:
            raise RuntimeError('Call lock_grasp_relation() before computing follower targets')

        p_L = np.asarray(p_L_meas, dtype=float)
        R_L = np.asarray(R_L_meas, dtype=float)
        p_F = np.asarray(p_F_meas, dtype=float)

        # 1.69m 긴 스팬 물체에서 Leader 손목의 중력 탄성 처짐(Roll/Pitch)이나 회전 중 단일 손목 추종 지연이
        # 레버암으로 증폭되지 않도록, 대형 회전 시에는 2.4m 양 베이스 기준선 회전각(dtheta_override)을 사용한다.
        if dtheta_override is not None:
            dyaw = float(dtheta_override)
        else:
            R_delta = R_L @ self.R_L_start.T
            dyaw = float(math.atan2(R_delta[1, 0], R_delta[0, 0]))
        R_L_level = rot3_z(dyaw) @ self.R_L_start

        p_F_kin = p_L + R_L_level @ self.p_rel_in_L
        R_F_des = R_L_level @ self.R_rel_L_to_F

        err_w = p_F - p_F_kin
        if self.adm.enabled:
            comp_raw = self.adm.kp_xy * err_w
            if self.adm.stiff_z:
                comp_raw[2] = 0.0
            self.adm_offset_w = (1.0 - self.adm.lpf_alpha) * self.adm_offset_w + self.adm.lpf_alpha * comp_raw
            xy_norm = float(np.hypot(self.adm_offset_w[0], self.adm_offset_w[1]))
            if xy_norm > self.adm.max_comp_xy_m:
                scale = self.adm.max_comp_xy_m / xy_norm
                self.adm_offset_w[0] *= scale
                self.adm_offset_w[1] *= scale
            if self.adm.stiff_z:
                self.adm_offset_w[2] = 0.0
        else:
            self.adm_offset_w[:] = 0.0

        p_F_des = p_F_kin + self.adm_offset_w
        span_nom = float(np.linalg.norm(self.p_rel_in_L))
        span_now = float(np.linalg.norm(p_F - p_L))
        diag = {
            'span_err_mm': (span_now - span_nom) * 1000.0,
            'kin_err_mm': float(np.linalg.norm(err_w)) * 1000.0,
            'adm_xy_mm': float(np.hypot(self.adm_offset_w[0], self.adm_offset_w[1])) * 1000.0,
            'leader_dyaw_deg': math.degrees(dyaw),
        }
        return p_F_des, R_F_des, diag


class FormationTransportController:
    """[Leader — 긴 부품 — Follower] 폐쇄 사슬 동기화 주행·회전 및 Leader 팔 목표 생성기."""

    def __init__(
        self,
        kp_xy: float = 1.65,
        kp_rel: float = 0.85,
        kp_yaw: float = 2.1,
        v_max: float = 0.40,
        w_max: float = 0.40,
    ):
        self.kp_xy = float(kp_xy)
        self.kp_rel = float(kp_rel)
        self.kp_yaw = float(kp_yaw)
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.locked = False

        self.c_base0 = np.zeros(2, dtype=float)
        self.theta_base0 = 0.0
        self.base_span0 = 0.0
        self.u_right0 = np.array([1.0, 0.0], dtype=float)
        self.v_fwd0 = np.array([0.0, 1.0], dtype=float)
        self.r_L0 = np.zeros(2, dtype=float)
        self.r_F0 = np.zeros(2, dtype=float)
        self.yaw_L0 = 0.0
        self.yaw_F0 = 0.0
        self.r_Ltcp_in_pair0 = np.zeros(2, dtype=float)
        self.z_Ltcp_cmd0 = 0.0
        self.R_L_cmd0 = np.eye(3, dtype=float)
        self.r_bumper_in_pair0 = np.zeros(2, dtype=float)
        self.alpha_v_in_pair0 = math.pi / 2.0

    def lock_formation(
        self,
        b_L_xy: np.ndarray,
        yaw_L: float,
        b_F_xy: np.ndarray,
        yaw_F: float,
        p_L_cmd_top: np.ndarray,
        R_L_cmd_top: np.ndarray,
        est_bumper_xy: Optional[np.ndarray] = None,
        est_bumper_v_axis: Optional[np.ndarray] = None,
    ) -> dict:
        """들기 완료 시점의 양 베이스 대형과 파지된 범퍼의 상대 기하를 잠근다."""
        b_L0 = np.asarray(b_L_xy, dtype=float)[:2]
        b_F0 = np.asarray(b_F_xy, dtype=float)[:2]
        self.c_base0 = 0.5 * (b_L0 + b_F0)
        d_base = b_F0 - b_L0
        self.base_span0 = float(np.linalg.norm(d_base))
        if self.base_span0 < 0.2:
            raise ValueError(f'Invalid inter-base span: {self.base_span0}')
        self.theta_base0 = float(math.atan2(d_base[1], d_base[0]))
        self.u_right0 = d_base / self.base_span0
        self.v_fwd0 = np.array([-self.u_right0[1], self.u_right0[0]], dtype=float)

        R2_inv0 = rot2(-self.theta_base0)
        self.r_L0 = R2_inv0 @ (b_L0 - self.c_base0)
        self.r_F0 = R2_inv0 @ (b_F0 - self.c_base0)
        self.yaw_L0 = float(yaw_L)
        self.yaw_F0 = float(yaw_F)

        p_cmd = np.asarray(p_L_cmd_top, dtype=float)
        self.r_Ltcp_in_pair0 = R2_inv0 @ (p_cmd[:2] - self.c_base0)
        self.z_Ltcp_cmd0 = float(p_cmd[2])
        self.R_L_cmd0 = np.asarray(R_L_cmd_top, dtype=float).copy()

        b_xy = np.asarray(est_bumper_xy, dtype=float)[:2] if est_bumper_xy is not None else (self.c_base0 + 0.58 * self.v_fwd0)
        self.r_bumper_in_pair0 = R2_inv0 @ (b_xy - self.c_base0)
        if est_bumper_v_axis is not None:
            va = np.asarray(est_bumper_v_axis, dtype=float)[:2]
            ang_v = float(math.atan2(va[1], va[0]))
        else:
            ang_v = float(math.atan2(self.v_fwd0[1], self.v_fwd0[0]))
        self.alpha_v_in_pair0 = wrap_angle(ang_v - self.theta_base0)
        self.locked = True
        return {
            'c_base0': self.c_base0.tolist(),
            'base_span0_m': round(self.base_span0, 4),
            'theta_base0_deg': round(math.degrees(self.theta_base0), 2),
        }

    def compute_place_formation_pose(
        self,
        place_xy: np.ndarray,
        place_yaw_rad: float,
    ) -> Tuple[np.ndarray, float, float]:
        """목표 수령 거치대 (place_xy, place_yaw_rad) 위에 범퍼를 정중앙 정렬시키는 양 베이스 대형 목표를 반환한다."""
        if not self.locked:
            raise RuntimeError('Call lock_formation() first')
        p_xy = np.asarray(place_xy, dtype=float)[:2]
        theta_dest = wrap_angle(float(place_yaw_rad) - self.alpha_v_in_pair0)
        dtheta_dest = wrap_angle(theta_dest - self.theta_base0)
        c_dest = p_xy - rot2(theta_dest) @ self.r_bumper_in_pair0
        return c_dest, theta_dest, dtheta_dest

    def plan_waypoints_to_place(
        self,
        place_xy: np.ndarray,
        place_yaw_rad: float,
        retreat_m: float = 1.05,
        v_cruise: float = 0.28,
        w_cruise: float = 0.22,
        corridor_waypoints: Optional[List[Tuple[float, float, Optional[float]]]] = None,
    ) -> List[dict]:
        """픽업 거치대 후진 이탈 -> (선택: 무장애 통로 경유점) -> 수령 거치대 진입 다구간 궤적을 생성한다.

        corridor_waypoints: [(x, y, heading_rad_or_None), ...]
          - 정비소 본 장면처럼 픽업 거치대와 수령 거치대(sim_config.yaml bumper_transport) 사이에
            TransferStation · Station1(리프트) 등이 있을 때 큰 길(corridor_xy)을 경유한다.
          - None 이면 기존 PR #36 3구간 직선 궤적과 100% 동일하게 동작한다.
        """
        c_dest, _, dtheta_dest = self.compute_place_formation_pose(place_xy, place_yaw_rad)
        v_place = np.array([math.cos(place_yaw_rad), math.sin(place_yaw_rad)], dtype=float)

        c_wp1 = self.c_base0 - float(retreat_m) * self.v_fwd0
        c_wp_predock = c_dest - float(retreat_m) * v_place
        c_wp_dock = c_dest

        def seg_duration(ca, da, cb, db, min_s=3.6):
            dist = float(np.linalg.norm(cb - ca))
            dang = abs(wrap_angle(db - da))
            arc = 0.5 * self.base_span0 * dang
            t_lin = 1.88 * (dist + 0.5 * arc) / max(v_cruise, 0.05)
            t_ang = 1.88 * dang / max(w_cruise, 0.05)
            return round(max(min_s, t_lin, t_ang) + 0.4, 2)

        segments = [
            {
                'name': 'transport_retreat',
                'c_start': self.c_base0.copy(),
                'dtheta_start': 0.0,
                'c_end': c_wp1,
                'dtheta_end': 0.0,
                'duration_s': seg_duration(self.c_base0, 0.0, c_wp1, 0.0, min_s=3.6),
            },
        ]

        prev_c = c_wp1
        prev_dtheta = 0.0
        if corridor_waypoints:
            for idx, wp in enumerate(corridor_waypoints):
                wx, wy = float(wp[0]), float(wp[1])
                wyaw = wp[2] if len(wp) >= 3 else None
                if not (math.isfinite(wx) and math.isfinite(wy)) or (wyaw is not None and not math.isfinite(float(wyaw))):
                    raise ValueError('corridor waypoint requires finite coordinates')
                c_next = np.array([wx, wy], dtype=float)
                if len(wp) >= 3 and wp[2] is not None:
                    theta_wp = wrap_angle(float(wp[2]) - self.alpha_v_in_pair0)
                    dtheta_next = wrap_angle(theta_wp - self.theta_base0)
                else:
                    dtheta_next = prev_dtheta
                segments.append({
                    'name': f'transport_corridor_{idx + 1}',
                    'c_start': prev_c,
                    'dtheta_start': prev_dtheta,
                    'c_end': c_next,
                    'dtheta_end': dtheta_next,
                    'duration_s': seg_duration(prev_c, prev_dtheta, c_next, dtheta_next, min_s=4.2),
                })
                prev_c = c_next
                prev_dtheta = dtheta_next

        segments.append({
            'name': 'transport_maneuver',
            'c_start': prev_c,
            'dtheta_start': prev_dtheta,
            'c_end': c_wp_predock,
            'dtheta_end': dtheta_dest,
            'duration_s': seg_duration(prev_c, prev_dtheta, c_wp_predock, dtheta_dest, min_s=5.5),
        })
        segments.append({
            'name': 'transport_dock',
            'c_start': c_wp_predock,
            'dtheta_start': dtheta_dest,
            'c_end': c_wp_dock,
            'dtheta_end': dtheta_dest,
            'duration_s': seg_duration(c_wp_predock, dtheta_dest, c_wp_dock, dtheta_dest, min_s=3.6),
        })
        return segments

    def leader_target_from_measured_bases(
        self,
        b_L_meas_xy: np.ndarray,
        b_F_meas_xy: np.ndarray,
        obj_dz: float = 0.0,
        obj_du: float = 0.0,
        obj_dv: float = 0.0,
    ) -> Tuple[np.ndarray, np.ndarray, float]:
        """실측 양 베이스 기준선(2.4m 베이스라인)으로부터 단일 차체 Yaw 진동 증폭이 없는 Leader TCP 목표를 계산한다."""
        if not self.locked:
            raise RuntimeError('Call lock_formation() first')
        b_Lm = np.asarray(b_L_meas_xy, dtype=float)[:2]
        b_Fm = np.asarray(b_F_meas_xy, dtype=float)[:2]
        c_m = 0.5 * (b_Lm + b_Fm)
        theta_m = float(math.atan2(b_Fm[1] - b_Lm[1], b_Fm[0] - b_Lm[0]))
        dtheta_m = wrap_angle(theta_m - self.theta_base0)

        p_xy = c_m + rot2(theta_m) @ (self.r_Ltcp_in_pair0 + np.array([obj_du, obj_dv], dtype=float))
        p_L_des = np.array([p_xy[0], p_xy[1], self.z_Ltcp_cmd0 + float(obj_dz)], dtype=float)
        R_L_des = rot3_z(dtheta_m) @ self.R_L_cmd0
        return p_L_des, R_L_des, dtheta_m

    def step_segment(
        self,
        tau: float,
        duration_s: float,
        c_start: np.ndarray,
        dtheta_start: float,
        c_end: np.ndarray,
        dtheta_end: float,
        b_L_meas_xy: np.ndarray,
        yaw_L_meas: float,
        b_F_meas_xy: np.ndarray,
        yaw_F_meas: float,
        obj_dz: float = 0.0,
        obj_du: float = 0.0,
        obj_dv: float = 0.0,
        ramp_s: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, dict]:
        """단일 운반 구간의 진행률 tau ∈ [0,1]에서 양 베이스 바퀴 명령과 Leader 팔 목표를 동시에 반환한다.

        ramp_s 가 None 이면 기존 min-jerk, 값이 있으면 ramp_cruise_profile(가감속 ramp_s 초 + 정속)을 쓴다.
        """
        if not self.locked:
            raise RuntimeError('Call lock_formation() first')

        if ramp_s is None:
            s = min_jerk(tau)
            ds_dt = min_jerk_vel(tau, duration_s)
        else:
            s, ds_dt = ramp_cruise_profile(float(tau) * float(duration_s), duration_s, ramp_s)

        c_s = np.asarray(c_start, dtype=float)[:2]
        c_e = np.asarray(c_end, dtype=float)[:2]
        ddtheta = wrap_angle(float(dtheta_end) - float(dtheta_start))

        c_ref = c_s + s * (c_e - c_s)
        dtheta_ref = wrap_angle(float(dtheta_start) + s * ddtheta)
        vc_ff = ds_dt * (c_e - c_s)
        wz_ff = ds_dt * ddtheta

        theta_ref = wrap_angle(self.theta_base0 + dtheta_ref)
        R2_ref = rot2(theta_ref)
        off_L = R2_ref @ self.r_L0
        off_F = R2_ref @ self.r_F0
        p_L_ref = c_ref + off_L
        p_F_ref = c_ref + off_F
        yaw_L_ref = wrap_angle(self.yaw_L0 + dtheta_ref)
        yaw_F_ref = wrap_angle(self.yaw_F0 + dtheta_ref)

        # 강체 회전 접선 속도 포함 피드포워드
        v_L_ff = vc_ff + wz_ff * np.array([-off_L[1], off_L[0]], dtype=float)
        v_F_ff = vc_ff + wz_ff * np.array([-off_F[1], off_F[0]], dtype=float)

        b_Lm = np.asarray(b_L_meas_xy, dtype=float)[:2]
        b_Fm = np.asarray(b_F_meas_xy, dtype=float)[:2]
        # 대칭 차체 간격 결합 피드백 (두 베이스가 벌어지면 서로 당기고 좁아지면 밀어내어 스팬 고정)
        err_rel = (b_Fm - b_Lm) - (p_F_ref - p_L_ref)

        v_L_w = v_L_ff + self.kp_xy * (p_L_ref - b_Lm) + self.kp_rel * err_rel
        v_F_w = v_F_ff + self.kp_xy * (p_F_ref - b_Fm) - self.kp_rel * err_rel
        w_L = wz_ff + self.kp_yaw * wrap_angle(yaw_L_ref - float(yaw_L_meas))
        w_F = wz_ff + self.kp_yaw * wrap_angle(yaw_F_ref - float(yaw_F_meas))

        wheels_L = world_vel_to_wheel_rates(v_L_w, w_L, float(yaw_L_meas), v_max=self.v_max, w_max=self.w_max)
        wheels_F = world_vel_to_wheel_rates(v_F_w, w_F, float(yaw_F_meas), v_max=self.v_max, w_max=self.w_max)

        p_L_des, R_L_des, dtheta_m = self.leader_target_from_measured_bases(
            b_Lm, b_Fm, obj_dz=obj_dz, obj_du=obj_du, obj_dv=obj_dv,
        )

        base_span_now = float(np.linalg.norm(b_Fm - b_Lm))
        c_m = 0.5 * (b_Lm + b_Fm)
        form_diag = {
            'base_span_err_mm': (base_span_now - self.base_span0) * 1000.0,
            'form_track_err_mm': float(np.linalg.norm(c_m - c_ref)) * 1000.0,
            'form_yaw_deg': math.degrees(dtheta_m),
            'form_dtheta_rad': float(dtheta_m),
            'form_yaw_err_deg': math.degrees(wrap_angle(dtheta_ref - dtheta_m)),
        }
        return wheels_L, wheels_F, p_L_des, R_L_des, form_diag
