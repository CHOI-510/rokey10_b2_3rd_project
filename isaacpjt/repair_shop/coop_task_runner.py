"""본 장면(run_sim.py) 통합용 두 로봇 협동 범퍼 운반 실행기 (PR #36 240Hz 물리 협동 ↔ PR #37 관제 · Nav2 연동).

표준 메시지(std_msgs/String)만 사용하여 cooperative_bridge_server 와 통신한다:
  구독 /coop_cmd    : "<cid> start_nav2 <task_id> <leader> <follower> <pickup> <receiving> <leader_home> <follower_home>"
                      "<cid> start <task_id> <leader> <follower> <pickup> <receiving> <leader_home> <follower_home>"
                      "<cid> stop"
  발행 /coop_result : "<cid> phase <phase_uint8> <leader_stopped> <follower_stopped>"
                      "<cid> nav2_return 1 1 0 0 <메시지>"   (start_nav2 모드: 수령 거치대 안착·통로 이탈 후 Nav2 복귀 인계)
                      "<cid> ok 1 1 1 0 <메시지>"
                      "<cid> fail <l_stop> <f_stop> <ret_home> <at_pickup> <메시지>"
"""
import csv
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
COOP_DIR = HERE / 'coop'
if str(COOP_DIR) not in sys.path:
    sys.path.insert(0, str(COOP_DIR))

from arm_link import q_inv, q_mul, q_rot, resolve_rigid_body_path, world_pose  # noqa: E402
from shop_config import asset_path, bumper_route_zones, load_common, load_locations, location  # noqa: E402
from dual_grasp_planner import (  # noqa: E402
    compute_adaptive_flank_goals,
    compute_optimal_dual_grasp,
    compute_optimal_wing_grasp,
    load_cad_bumper_vertices,
    rotm_to_quat_wxyz,
)
from leader_follower_ctrl import (  # noqa: E402
    AdmittanceConfig,
    FormationTransportController,
    LeaderFollowerCoordinator,
    MecanumFormationDriver,
    RIDGEBACK_WHEEL_NAMES,
    min_jerk,
    wrap_angle,
)

COOP_CMD = '/coop_cmd'
COOP_RESULT = '/coop_result'

PHASE_GATHERING = 1
PHASE_TRANSPORTING = 2
PHASE_SEATING = 3
PHASE_RETREATING = 4
PHASE_RETURNING = 5
PHASE_STOPPING = 6

_TRAVEL_Q = np.deg2rad([0.0, -125.0, 125.0, 90.0, 90.0, 0.0])
_HIGH_OUT_L = np.deg2rad([35.0, -100.0, 50.0, -40.0, -90.0, 0.0])
_HIGH_OUT_F = np.deg2rad([-35.0, -100.0, 50.0, -40.0, -90.0, 0.0])
_GRASP_SEED_Q = np.deg2rad([0.0, -70.0, 95.0, -115.0, -90.0, 0.0])
_GRASP_SEED_RAISED_Q = np.deg2rad([0.0, -52.0, 98.0, -135.0, -90.0, 0.0])


def _quat_to_rotm(q) -> np.ndarray:
    w, x, y, z = [float(v) for v in q]
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def _yaw_from_quat(q) -> float:
    R = _quat_to_rotm(q)
    return float(math.atan2(R[1, 0], R[0, 0]))


class _RuntimeCoopRobot:
    """run_sim.py 활성 로봇 1대에 대한 메카넘 바퀴 + UR10e IK + 2F-140 240Hz 직접 제어 핸들."""

    def __init__(self, world, rcfg: dict):
        import omni.usd
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver, interface_config_loader
        from pxr import PhysxSchema, Usd, UsdPhysics

        self.name = rcfg['name']
        self.rcfg = rcfg
        self.prim_path = rcfg['prim']
        self.tcp_prim = rcfg['tcp_prim']
        self.base_link = f'{self.prim_path}/base_link'
        self.ur_base = f'{self.prim_path}/ur_base_link'
        self.world = world

        stage = omni.usd.get_context().get_stage()
        if not stage.GetPrimAtPath(self.base_link).IsValid():
            self.base_link = f'{self.prim_path}/chassis_link'
        root = stage.GetPrimAtPath(self.prim_path)
        prims = list(Usd.PrimRange(root))
        roots = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if len(roots) != 1:
            raise RuntimeError(f'{self.prim_path}: ArticulationRoot={len(roots)}')

        self.art_root = str(roots[0].GetPath())
        self.art = Articulation(self.art_root)
        dofs = list(self.art.dof_names)
        self.wheel_idx = np.array([dofs.index(w) for w in RIDGEBACK_WHEEL_NAMES], dtype=np.int32)

        cfg = interface_config_loader.load_supported_motion_policy_config('UR10e', 'RMPflow')
        self.ik = LulaKinematicsSolver(cfg['robot_description_path'], cfg['urdf_path'])
        prefix = 'ur_' if 'ur_shoulder_pan_joint' in dofs else ''
        self.arm_idx = np.array([dofs.index(prefix + n) for n in self.ik.get_joint_names()], dtype=np.int32)

        lower, upper = self.art.get_dof_limits()
        self.limits = np.column_stack((lower.numpy()[0], upper.numpy()[0]))

        f_idx = dofs.index('gripper_finger_joint')
        f_path = next(p.GetPath() for p in prims if p.GetName() == 'gripper_finger_joint')
        opened, closed = self.limits[f_idx]
        f_indices, gearing, offsets = [f_idx], [1.0], [0.0]
        for p in prims:
            drive = UsdPhysics.DriveAPI(p, 'angular')
            mimic = PhysxSchema.PhysxMimicJointAPI(p, 'rotX')
            if drive and mimic and f_path in mimic.GetReferenceJointRel().GetTargets():
                f_indices.append(dofs.index(str(p.GetName())))
                gearing.append(-mimic.GetGearingAttr().Get())
                offsets.append(-np.deg2rad(mimic.GetOffsetAttr().Get()))
        self.finger_idx = np.array(f_indices, dtype=np.int32)
        self.finger_gearing = np.asarray(gearing, dtype=float)
        self.finger_offsets = np.asarray(offsets, dtype=float)
        self.finger_open_rad = float(opened)
        self.finger_close_rad = float(closed)

        tool_pos, tool_quat = world_pose(f'{self.prim_path}/{prefix}tool0')
        tcp_pos, tcp_quat = world_pose(self.tcp_prim)
        self.tcp_offset = q_rot(q_inv(tool_quat), tcp_pos - tool_pos)
        self.tcp_rotation = q_mul(q_inv(tool_quat), tcp_quat)

        # PR #36 CoopRobotHandle 표준 파지 프레임 캘리브레이션 [close_ax, width_ax, app_ax]
        R_tcp = _quat_to_rotm(tcp_quat)
        p_lpad, _ = world_pose(f'{self.prim_path}/gripper_left_inner_finger_pad')
        p_rpad, _ = world_pose(f'{self.prim_path}/gripper_right_inner_finger_pad')
        p_gbase, _ = world_pose(f'{self.prim_path}/gripper_robotiq_140_base_link')
        close_loc = R_tcp.T @ (np.asarray(p_rpad, float) - np.asarray(p_lpad, float))
        close_loc /= np.linalg.norm(close_loc)
        app_loc = R_tcp.T @ (np.asarray(tcp_pos, float) - np.asarray(p_gbase, float))
        app_loc -= np.dot(app_loc, close_loc) * close_loc
        app_loc /= np.linalg.norm(app_loc)
        width_loc = np.cross(app_loc, close_loc)
        width_loc /= np.linalg.norm(width_loc)
        self.R_canon_in_tcp = np.column_stack([close_loc, width_loc, app_loc])

        # 물리 콜백(240Hz) 안에서도 최신 자세를 읽도록 PhysX 텐서 뷰에서 링크 자세를 직접 가져온다.
        # USD Xform 은 렌더 업데이트(기본 30Hz) 때만 갱신되어 서브스텝 8회 중 7회는 낡은 값이다.
        self.pose_source = str(rcfg.get('_coop_pose_source', 'physics'))
        self._tview = None
        self._anchors = {}
        if self.pose_source == 'physics':
            self._init_tensor_pose(stage)

    # ── 자세 읽기 (physics: PhysX 텐서 · usd: 기존 USD Xform) ──────────
    def _init_tensor_pose(self, stage):
        import omni.physics.tensors as tensors
        self._sim_view = tensors.create_simulation_view('numpy')
        self._sim_view.set_subspace_roots('/')
        self._tview = self._sim_view.create_articulation_view(self.art_root)
        link_paths = list(self._tview.link_paths[0])
        index = {p: i for i, p in enumerate(link_paths)}
        lt = self._link_transforms()
        for key, path in (('base', self.base_link), ('ur_base', self.ur_base), ('tcp', self.tcp_prim)):
            anc = stage.GetPrimAtPath(path)
            while anc and anc.IsValid() and str(anc.GetPath()) not in index:
                anc = anc.GetParent()
            if not anc or not anc.IsValid() or str(anc.GetPath()) not in index:
                raise RuntimeError(f'{path}: 상위 articulation 링크를 찾지 못함')
            li = index[str(anc.GetPath())]
            # 링크 → prim 고정 오프셋은 USD(정지 상태 · 렌더 경계)에서 한 번만 잰다
            p_link_usd, q_link_usd = world_pose(str(anc.GetPath()))
            p_prim, q_prim = world_pose(path)
            d = q_rot(q_inv(q_link_usd), np.asarray(p_prim) - np.asarray(p_link_usd))
            q_rel = q_mul(q_inv(q_link_usd), q_prim)
            self._anchors[key] = (li, d, q_rel)
            p0, _ = self._anchor_pose(key, lt)
            gap = float(np.linalg.norm(p0 - np.asarray(p_prim)))
            print(f'[coop_runner] {self.name} {key}: 링크 {anc.GetName()} 기준 텐서 자세 (USD 대비 {gap*1000:.1f}mm)', flush=True)

    def _link_transforms(self):
        t = np.asarray(self._tview.get_link_transforms(), dtype=float)
        return t.reshape(-1, 7) if t.ndim == 3 else t.reshape(-1, 7)

    def _anchor_pose(self, key, lt=None):
        li, d, q_rel = self._anchors[key]
        row = (self._link_transforms() if lt is None else lt)[li]
        q_link = np.array([row[6], row[3], row[4], row[5]], dtype=float)
        p = row[:3] + q_rot(q_link, d)
        return np.asarray(p, dtype=float), q_mul(q_link, q_rel)

    def pose(self, key: str):
        if self._tview is not None:
            return self._anchor_pose(key)
        path = {'base': self.base_link, 'ur_base': self.ur_base, 'tcp': self.tcp_prim}[key]
        p, q = world_pose(path)
        return np.asarray(p, dtype=float), np.asarray(q, dtype=float)

    def usd_pose(self, key: str):
        path = {'base': self.base_link, 'ur_base': self.ur_base, 'tcp': self.tcp_prim}[key]
        p, q = world_pose(path)
        return np.asarray(p, dtype=float), np.asarray(q, dtype=float)

    def tcp_rot_for_canonical_grasp(self, R_world_from_canon: np.ndarray) -> np.ndarray:
        return np.asarray(R_world_from_canon, float) @ self.R_canon_in_tcp.T

    def shoulder_world(self) -> np.ndarray:
        p, _ = self.pose('ur_base')
        return np.asarray(p, dtype=float) + np.array([0.0, 0.0, 0.1807])

    def base_xy_yaw(self) -> Tuple[np.ndarray, float]:
        p, q = self.pose('base')
        return np.asarray(p[:2], dtype=float), _yaw_from_quat(q)

    def tcp_pose_world(self) -> Tuple[np.ndarray, np.ndarray]:
        p, q = self.pose('tcp')
        return np.asarray(p, dtype=float), _quat_to_rotm(q)

    def get_arm_q(self) -> np.ndarray:
        return self.art.get_dof_positions(dof_indices=self.arm_idx).numpy()[0].astype(float)

    def get_wheel_vel(self) -> np.ndarray:
        return self.art.get_dof_velocities(dof_indices=self.wheel_idx).numpy()[0].astype(float)

    def get_finger_rad(self) -> float:
        return float(self.art.get_dof_positions(dof_indices=self.finger_idx[:1]).numpy()[0][0])

    def set_wheel_rates(self, rates):
        self.art.set_dof_velocity_targets(np.asarray(rates, dtype=float), dof_indices=self.wheel_idx)

    def stop_wheels(self):
        self.set_wheel_rates(np.zeros(4, dtype=float))

    def set_arm_q_smooth(self, q_target: np.ndarray, max_speed_rad_s: float = 1.6, dt: Optional[float] = None) -> bool:
        step_dt = float(dt) if (dt is not None and dt > 0.0) else float(self.world.get_physics_dt())
        tgt = np.asarray(q_target, dtype=float)
        cur = self.art.get_dof_position_targets(dof_indices=self.arm_idx).numpy()[0].astype(float)
        vmax = min(max_speed_rad_s * getattr(self, 'arm_scale', 1.0), 3.0)   # UR10e 관절 한계 3.14 rad/s 미만으로 제한
        # 관절별로 따로 클립하면 짧게 움직일 관절은 먼저 도착하고 긴 관절은 늦게 도착해 중간 자세가 비틀린다.
        # 가장 멀리 가는 관절 기준으로 전체를 같은 비율로 줄여 모든 관절이 동시에 도착하게 한다.
        delta = tgt - cur
        dmax = float(np.max(np.abs(delta)))
        lim = vmax * step_dt
        step = delta * (lim / dmax) if dmax > lim else delta
        self.art.set_dof_position_targets(cur + step, dof_indices=self.arm_idx)
        meas = self.get_arm_q()
        return bool(np.max(np.abs(tgt - meas)) < np.deg2rad(2.5))

    def hold_current_arm(self):
        q = self.get_arm_q()
        self.art.set_dof_position_targets(q, dof_indices=self.arm_idx)

    def set_finger_target(self, primary_rad: float):
        r = float(np.clip(primary_rad, self.finger_open_rad, self.finger_close_rad))
        targets = r * self.finger_gearing + self.finger_offsets
        self.art.set_dof_position_targets(targets, dof_indices=self.finger_idx)

    def solve_ik_tcp(self, pos_w: np.ndarray, R_w: np.ndarray, warm_start: Optional[np.ndarray] = None):
        """PR #36 CoopRobotHandle.solve_ik_tcp 동일 구현 (+0.25m 상향 받침대용 _GRASP_SEED_RAISED_Q 폴백 포함)."""
        quat_w = rotm_to_quat_wxyz(R_w)
        tool_quat = q_mul(quat_w, q_inv(self.tcp_rotation))
        tool_pos = np.asarray(pos_w, dtype=float) - q_rot(tool_quat, self.tcp_offset)
        ub_p, ub_q = self.pose('ur_base')
        self.ik.set_robot_base_pose(ub_p, ub_q)
        seed = self.get_arm_q() if warm_start is None else np.asarray(warm_start, dtype=float)
        q_sol, ok = self.ik.compute_inverse_kinematics(
            'tool0', tool_pos, tool_quat, warm_start=seed,
            position_tolerance=0.002, orientation_tolerance=0.02,
        )
        if not ok:
            for fb_seed in (_GRASP_SEED_RAISED_Q, _GRASP_SEED_Q):
                q_sol, ok = self.ik.compute_inverse_kinematics(
                    'tool0', tool_pos, tool_quat, warm_start=fb_seed,
                    position_tolerance=0.003, orientation_tolerance=0.03,
                )
                if ok:
                    break
        if not ok:
            return seed, False
        lim = self.limits[self.arm_idx]
        q_arr = np.array(q_sol, dtype=float)
        if not (np.all(q_arr >= lim[:, 0] - 1e-3) and np.all(q_arr <= lim[:, 1] + 1e-3)):
            return seed, False
        # 회전 관절은 2π 주기라 같은 자세에 여러 각이 있다. 시드에 가장 가까운 등가각을 고른다
        # (IK 가 J6 을 +204° 로 돌려놓고 다음 단계에서 -220° 로 되돌리는 불필요한 회전 방지).
        for j in range(q_arr.shape[0]):
            best_j = q_arr[j]
            for k in (-1, 1):
                cand = q_arr[j] + k * 2.0 * math.pi
                if lim[j, 0] - 1e-3 <= cand <= lim[j, 1] + 1e-3 and abs(cand - seed[j]) < abs(best_j - seed[j]):
                    best_j = cand
            q_arr[j] = best_j
        return np.clip(q_arr, lim[:, 0], lim[:, 1]), True


class CoopTaskRunner:
    """240Hz 물리 서브스텝 콜백으로 협동 범퍼 파지·폐쇄사슬 운반·안착을 수행하는 실행기."""

    def __init__(self, world, arms_by_name: dict, cfg: dict):
        import rclpy
        from std_msgs.msg import String

        self._String = String
        self.world = world
        self.arms_by_name = arms_by_name
        self.cfg = cfg
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('isaac_coop_task_runner')
        self.pub = self.node.create_publisher(String, COOP_RESULT, 20)
        self.node.create_subscription(String, COOP_CMD, self._on_cmd, 10)

        self._queue: List[tuple] = []
        self._stops = set()
        self._active: Optional[dict] = None
        self._handles: Dict[str, _RuntimeCoopRobot] = {}
        self._cad_local: Optional[np.ndarray] = None
        self._physics_attached = False
        self._tick = 0
        self._ik_due = True
        self._bumper_view = None

        # 협동 운반 제어 설정 (sim_config.yaml unified_env.bumper_transport.control · 실험용 환경변수 우선)
        ccfg = (((cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('control') or {})
        env = os.environ
        self.pose_source = env.get('COOP_POSE_SOURCE', str(ccfg.get('pose_source', 'physics')))
        ik_hz = float(env.get('COOP_IK_HZ', ccfg.get('ik_hz', 120.0)))
        self.physics_hz = 1.0 / float(world.get_physics_dt())
        self.ik_div = max(1, math.ceil(self.physics_hz / max(ik_hz, 1.0)))
        self.profile = env.get('COOP_PROFILE', str(ccfg.get('profile', 'ramp')))
        self.ramp_s = float(env.get('COOP_RAMP_S', ccfg.get('ramp_s', 1.5)))
        self.merge_collinear = str(env.get('COOP_MERGE', ccfg.get('merge_collinear', True))).lower() in ('1', 'true', 'yes')
        self.drop_guard_dz = float(env.get('COOP_DROP_GUARD_DZ', ccfg.get('drop_guard_dz_m', 0.05)))
        self.trace_path = env.get('COOP_TRACE_CSV', ccfg.get('trace_csv') or '')
        self.diag_path = env.get('COOP_DIAG_JSON', '')
        self.preload_rad = float(env.get('COOP_PRELOAD_RAD', ccfg.get('preload_rad', 0.038)))
        # 대형 추종 지연이 이 값(mm)을 넘으면 기준 궤적 진행을 멈춰 로봇이 따라잡게 한다 (0 = 끔)
        self.track_gov_mm = float(env.get('COOP_TRACK_GOV_MM', ccfg.get('track_governor_mm', 150.0)))
        # 속도: 빈 손 이동 구간만 팔 속도를 배율로 올리고, 운반 속도는 따로 지정 (접촉·운반 구간 팔 속도는 그대로)
        arm_m = ((cfg.get('motion') or {}).get('arm') or {})
        self.free_scale = float(env.get('COOP_FREE_SCALE', arm_m.get('coop_free_arm_scale', ccfg.get('free_arm_scale', 1.25)))) * float(arm_m.get('speed_scale', 1.0))
        self.carry_v = float(env.get('COOP_CARRY_V', ccfg.get('carry_v_mps', 0.34)))
        self.carry_w = float(env.get('COOP_CARRY_W', ccfg.get('carry_w_rad_s', 0.20)))
        self.free_gather_v = float(env.get('COOP_GATHER_V', ccfg.get('gather_v_mps', 1.15)))
        self.corner_turn = str(env.get('COOP_CORNER_TURN', ccfg.get('corner_turn', True))).lower() in ('1', 'true', 'yes')
        self.track_gov_deg = float(env.get('COOP_TRACK_GOV_DEG', ccfg.get('track_governor_deg', 3.0)))
        self.release_out_m = float(env.get('COOP_RELEASE_OUT_M', ccfg.get('release_out_m', 0.16)))
        self.level_gain = float(env.get('COOP_LEVEL_GAIN', ccfg.get('level_gain', 0.6)))
        self.level_max_deg = float(env.get('COOP_LEVEL_MAX_DEG', ccfg.get('level_max_deg', 12.0)))
        # 손잡이 파지 인식: marker = 손목 카메라 ArUco 로 손잡이·범퍼 자세 추정 (GT 는 오차 기록만), gt = 시뮬 좌표
        self.perception = str(env.get('COOP_PERCEPTION', ccfg.get('grasp_perception', 'gt'))).lower()
        # 범퍼 대략 위치: seg = 손목 카메라 + seg13 AI 분할(front_bumper)로 포착, stand = 거치대 설정값만 사용
        self.bumper_detect = str(env.get('COOP_BUMPER_DETECT', ccfg.get('bumper_detect', 'stand'))).lower()
        self.gather_half_flank = float(env.get('COOP_HALF_FLANK_M', ccfg.get('gather_half_flank_m', 1.24)))
        self.observe_descent_speed = float(env.get('COOP_OBS_DESCENT_SPEED', arm_m.get('coop_observe_descent_rad_s', ccfg.get('observe_descent_speed', 0.55))))
        self.seg_python = os.path.expanduser(os.environ.get(
            'COBOT3_SEG13_PYTHON', str(ccfg.get('seg_python', '~/3rd_project_ws/envs/seg13/bin/python'))))
        self.snap_dir = env.get('COOP_SNAP_DIR', '')
        self._snap_queue: list = []
        self._snap_done: set = set()
        self._snap_rp = None
        self._snap_ann = None
        # 운반 과정 GIF 프레임 (COOP_GIF_DIR 지정 시, 파지~손가락 빼기 구간)
        self.gif_dir = env.get('COOP_GIF_DIR', '')
        self.gif_every = max(1, int(env.get('COOP_GIF_EVERY_TICKS', self._ticks(0.5))))
        self._gif_rp = None
        self._gif_ann = None
        self._gif_n = 0
        self._gif_eye = None
        self.stop_after_lift = env.get('COOP_STOP_AFTER_LIFT', '0').lower() in ('1', 'true', 'yes')
        self.diag: dict = {}
        self._trace_f = None
        self._trace_w = None
        self._wall0 = time.monotonic()
        print(
            f'[coop_runner] 제어 설정: pose={self.pose_source} ik={self.physics_hz/self.ik_div:.0f}Hz '
            f'profile={self.profile} ramp={self.ramp_s}s merge={self.merge_collinear} '
            f'drop_guard={self.drop_guard_dz}m trace={self.trace_path or "-"}',
            flush=True,
        )

        self._homes = {name: location(name) for name in load_locations() if name.startswith('charge_')}
        print(f'[coop_runner] {COOP_CMD} 대기 ({self.physics_hz:g}Hz 물리 콜백 지원)', flush=True)

    def _ticks(self, seconds):
        return max(1, int(round(seconds * self.physics_hz)))

    def attach_physics(self, world):
        if self._physics_attached:
            return
        self._physics_attached = True
        world.add_physics_callback('coop_task_runner_240hz', self.step_physics)

    def _get_cad_vertices(self) -> np.ndarray:
        if self._cad_local is None:
            self._cad_local = load_cad_bumper_vertices(str(asset_path('car')))
        return self._cad_local

    def _on_cmd(self, msg):
        parts = msg.data.strip().split()
        if len(parts) == 2 and parts[1] == 'stop':
            self._stops.add(parts[0])
            print(f'[coop_runner] ← {parts[0]} stop', flush=True)
            return
        if len(parts) == 9 and parts[1] in ('start', 'start_nav2'):
            cid, mode, task_id, lid, fid, pickup, receiving, lhome, fhome = parts
            self._queue.append((cid, mode, task_id, lid, fid, pickup, receiving, lhome, fhome))
            print(f'[coop_runner] ← {cid} {mode} {task_id} ({lid},{fid}) {pickup}->{receiving}', flush=True)

    def _emit_phase(self, cid: str, phase: int, l_stop: bool = False, f_stop: bool = False):
        self.pub.publish(self._String(data=f'{cid} phase {phase} {int(l_stop)} {int(f_stop)}'))

    def _emit_nav2_return(self, cid: str, note: str):
        text = f'{cid} nav2_return 1 1 0 0 {note}'
        self.pub.publish(self._String(data=text))
        print(f'[coop_runner] → {text}', flush=True)

    def _emit_done(self, cid: str, ok: bool, l_stop: bool, f_stop: bool, ret_home: bool, at_pickup: bool, note: str):
        kind = 'ok' if ok else 'fail'
        text = f'{cid} {kind} {int(l_stop)} {int(f_stop)} {int(ret_home)} {int(at_pickup)} {note}'
        self.pub.publish(self._String(data=text))
        print(f'[coop_runner] → {text}', flush=True)

    def _get_handle(self, rid: str) -> _RuntimeCoopRobot:
        if rid not in self._handles:
            rcfg = dict(self.arms_by_name[rid].rcfg)
            rcfg['_coop_pose_source'] = self.pose_source
            self._handles[rid] = _RuntimeCoopRobot(self.world, rcfg)
        return self._handles[rid]

    def _corridor_xy(self) -> Tuple[float, float]:
        """운반 대형이 꺾는 모서리 (sim_config.yaml bumper_transport.corridor_xy)."""
        x, y = self.cfg['unified_env']['bumper_transport']['corridor_xy']
        return float(x), float(y)

    def _resolve_stands(self, pickup_loc: str, receiving_loc: str) -> Tuple[dict, dict]:
        eff_pickup = 'coop_stage_leader' if pickup_loc == 'bumper_pickup' else pickup_loc
        bumper_route_zones(eff_pickup, receiving_loc)
        bcfg = self.cfg['unified_env']['bumper_transport']
        try:
            return bcfg['pickup_stand'], bcfg['receiving_stands'][receiving_loc]
        except KeyError as exc:
            raise ValueError(f'Isaac 범퍼 거치대 바인딩 누락: {exc}') from exc

    # ── 보조: 범퍼 자세 · IK 주기 · 구간 재계획 · 기록 ─────────────────
    def _bumper_pose(self, ctx: dict):
        """범퍼 강체 자세 (physics 모드면 PhysX 텐서에서 최신값)."""
        if self.pose_source == 'physics':
            if self._bumper_view is None:
                import omni.physics.tensors as tensors
                self._bumper_sim = tensors.create_simulation_view('numpy')
                self._bumper_sim.set_subspace_roots('/')
                self._bumper_view = self._bumper_sim.create_rigid_body_view(resolve_rigid_body_path(ctx['bpath']))
            t = np.asarray(self._bumper_view.get_transforms(), dtype=float).reshape(-1, 7)[0]
            return t[:3].copy(), np.array([t[6], t[3], t[4], t[5]], dtype=float)
        bp = world_pose(ctx['bpath'])
        return (None, None) if bp is None else (np.asarray(bp[0], float), np.asarray(bp[1], float))

    def _ik(self, ctx: dict, slot: str, robot: '_RuntimeCoopRobot', p, R):
        """IK 를 ik_hz 주기로만 풀고, 그 사이 물리 스텝은 직전 해를 그대로 쓴다 (관절 드라이브는 매 스텝 유지)."""
        cache = ctx.setdefault('_ik_cache', {})
        if self._ik_due or slot not in cache:
            t0 = time.perf_counter()
            cache[slot] = robot.solve_ik_tcp(p, R)
            ctx['_ik_ms'] = ctx.get('_ik_ms', 0.0) + (time.perf_counter() - t0) * 1000.0
        return cache[slot]

    def _retime_segments(self, segs: list, span_m: float) -> list:
        """가감속+정속 프로파일용으로 구간 시간을 다시 잡고, 같은 방향으로 이어지는 구간은 합쳐 중간 정지를 없앤다."""
        v = self.carry_v
        w = self.carry_w
        if self.merge_collinear:
            merged = []
            for seg in segs:
                if merged and seg['name'] != 'transport_dock':
                    prev = merged[-1]
                    d0 = np.asarray(prev['c_end'], float) - np.asarray(prev['c_start'], float)
                    d1 = np.asarray(seg['c_end'], float) - np.asarray(seg['c_start'], float)
                    n0, n1 = float(np.linalg.norm(d0)), float(np.linalg.norm(d1))
                    same_rot = abs(wrap_angle(prev['dtheta_end'] - prev['dtheta_start'])) < 1e-6 and \
                        abs(wrap_angle(seg['dtheta_end'] - seg['dtheta_start'])) < 1e-6
                    if same_rot and n0 > 1e-3 and n1 > 1e-3 and float(np.dot(d0, d1)) / (n0 * n1) > 0.995:
                        prev = dict(prev)
                        prev['name'] = f"{prev['name']}+{seg['name']}"
                        prev['c_end'] = seg['c_end']
                        prev['dtheta_end'] = seg['dtheta_end']
                        merged[-1] = prev
                        continue
                merged.append(dict(seg))
            segs = merged
        for seg in segs:
            dist = float(np.linalg.norm(np.asarray(seg['c_end'], float) - np.asarray(seg['c_start'], float)))
            dang = abs(wrap_angle(float(seg['dtheta_end']) - float(seg['dtheta_start'])))
            arc = 0.5 * span_m * dang
            seg['duration_s'] = round(max(2.0 * self.ramp_s + 0.5,
                                          (dist + 0.5 * arc) / v + self.ramp_s,
                                          dang / w + self.ramp_s), 2)
        return segs

    def _trace(self, ctx: dict, L, F, sim_now: float, extra: Optional[dict] = None):
        if not self.trace_path or self._tick % self._ticks(1.0 / 60.0):
            return
        try:
            bp, bq = self._bumper_pose(ctx)
            R = _quat_to_rotm(bq) if bq is not None else np.eye(3)
            roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
            pitch = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0]))))
            bL, _ = L.pose('base')
            bLu, _ = L.usd_pose('base')
            pL, _ = L.pose('tcp')
            pF, _ = F.pose('tcp')
            row = {
                'sim_s': round(sim_now, 4),
                'wall_s': round(time.monotonic() - self._wall0, 3),
                'stage': ctx['stage_name'],
                'seg': ctx.get('seg_idx', -1),
                'bumper_x': round(float(bp[0]), 4) if bp is not None else '',
                'bumper_y': round(float(bp[1]), 4) if bp is not None else '',
                'bumper_z': round(float(bp[2]), 4) if bp is not None else '',
                'bumper_roll_deg': round(roll, 3),
                'bumper_pitch_deg': round(pitch, 3),
                'finger_L_rad': round(L.get_finger_rad(), 4),
                'finger_F_rad': round(F.get_finger_rad(), 4),
                'tcp_span_m': round(float(np.linalg.norm(pF - pL)), 5),
                'base_L_x': round(float(bL[0]), 4),
                'base_L_y': round(float(bL[1]), 4),
                'base_L_usd_lag_mm': round(float(np.linalg.norm(bL[:2] - bLu[:2])) * 1000.0, 2),
                'ik_ms_acc': round(ctx.get('_ik_ms', 0.0), 2),
            }
            row.update(extra or {})
            if self._trace_w is None:
                Path(self.trace_path).parent.mkdir(parents=True, exist_ok=True)
                self._trace_f = open(self.trace_path, 'w', newline='', encoding='utf-8')
                self._trace_cols = list(row.keys()) + ['span_err_mm', 'kin_err_mm', 'form_track_err_mm', 'base_span_err_mm', 'form_yaw_err_deg', 'level_err_deg', 'level_corr_deg']
                self._trace_w = csv.DictWriter(self._trace_f, fieldnames=self._trace_cols, extrasaction='ignore')
                self._trace_w.writeheader()
            self._trace_w.writerow(row)
            ctx['_ik_ms'] = 0.0
            if self._tick % self._ticks(1.0) == 0:
                self._trace_f.flush()
        except Exception as exc:  # noqa: BLE001 - 기록 실패가 운반을 멈추면 안 된다
            if not getattr(self, '_trace_warned', False):
                print(f'[coop_runner] trace 기록 실패: {exc}', flush=True)
                self._trace_warned = True

    # ── 진단: 파지 기하 (범퍼 계획 좌표계 u=길이, v=로봇→범퍼, w=위) ─────
    def _in_plan_frame(self, ctx: dict, p) -> list:
        plan = ctx['plan']
        o = np.asarray(plan.frame_origin_world, float)
        axes = [np.asarray(a, float) for a in (plan.long_axis_world, plan.front_axis_world, plan.up_axis_world)]
        d = np.asarray(p, float) - o
        return [round(float(np.dot(d, a)), 4) for a in axes]

    def _pad_diag(self, ctx: dict, robot: '_RuntimeCoopRobot') -> dict:
        pl, _ = world_pose(f'{robot.prim_path}/gripper_left_inner_finger_pad')
        pr, _ = world_pose(f'{robot.prim_path}/gripper_right_inner_finger_pad')
        ptcp, Rtcp = robot.tcp_pose_world()
        close_w = Rtcp @ robot.R_canon_in_tcp[:, 0]
        app_w = Rtcp @ robot.R_canon_in_tcp[:, 2]
        plan = ctx['plan']
        return {
            'finger_rad': round(robot.get_finger_rad(), 4),
            'pad_center_gap_m': round(float(np.linalg.norm(np.asarray(pr) - np.asarray(pl))), 4),
            'pad_L_uvw': self._in_plan_frame(ctx, pl),
            'pad_R_uvw': self._in_plan_frame(ctx, pr),
            'tcp_uvw': self._in_plan_frame(ctx, ptcp),
            'close_axis_dot_v': round(float(np.dot(close_w, plan.front_axis_world)), 3),
            'close_axis_dot_w': round(float(np.dot(close_w, plan.up_axis_world)), 3),
            'approach_axis_dot_v': round(float(np.dot(app_w, plan.front_axis_world)), 3),
        }

    def _write_diag(self):
        if not self.diag_path:
            return
        try:
            import json
            Path(self.diag_path).parent.mkdir(parents=True, exist_ok=True)
            Path(self.diag_path).write_text(json.dumps(self.diag, indent=2, ensure_ascii=False), encoding='utf-8')
        except Exception as exc:  # noqa: BLE001
            print(f'[coop_runner] diag 기록 실패: {exc}', flush=True)

    def _level(self, ctx: dict, L, F, RL, RF, dt: float, update: bool):
        """운반 중 범퍼가 그립 축(두 손을 잇는 선) 둘레로 서서히 숙여지는 것을 두 손목을 같은 각도로 되돌려 0°로 유지한다.

        범퍼 자세는 시뮬레이터 정답(GT)을 쓴다 — 실제 적용 시 손목 카메라·F/T 센서 추정으로 대체 필요 (제안 3 과 같은 한계).
        """
        if self.level_gain <= 0.0 or ctx.get('level_Rb0') is None:
            return RL, RF
        pLm, _ = L.tcp_pose_world()
        pFm, _ = F.tcp_pose_world()
        u = np.asarray(pFm, float) - np.asarray(pLm, float)
        u /= max(np.linalg.norm(u), 1e-9)
        if update:
            _, bq = self._bumper_pose(ctx)
            if bq is not None:
                dR = _quat_to_rotm(bq) @ ctx['level_Rb0'].T
                rv = 0.5 * np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]], float)
                a_u = float(np.dot(rv, u))            # 그립 축 둘레 기울기 (rad, 소각 근사)
                ctx['level_err_deg'] = math.degrees(a_u)
                lim = math.radians(self.level_max_deg)
                ctx['level_corr'] = float(np.clip(ctx.get('level_corr', 0.0) - self.level_gain * a_u * dt, -lim, lim))
        c = float(ctx.get('level_corr', 0.0))
        if abs(c) < 1e-9:
            return RL, RF
        K = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]], float)
        Rc = np.eye(3) + math.sin(c) * K + (1.0 - math.cos(c)) * (K @ K)
        return Rc @ np.asarray(RL, float), Rc @ np.asarray(RF, float)

    def _check_placed(self, ctx: dict):
        """팔이 빠진 뒤 범퍼가 수령 거치대 위에 똑바로 놓였는지 검사한다 (xy 10cm · 높이 3cm · 기울기 5° 이내)."""
        try:
            bp, bq = self._bumper_pose(ctx)
            R = _quat_to_rotm(bq)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
            sx, sy = float(ctx['recv_st']['xy'][0]), float(ctx['recv_st']['xy'][1])
            dxy = math.hypot(float(bp[0]) - sx, float(bp[1]) - sy)
            z_ref = float(ctx.get('bumper_z0', bp[2])) - float(ctx['pickup_st'].get('top_z', 0.25)) + float(ctx['recv_st'].get('top_z', 0.25))
            dz = float(bp[2]) - z_ref
            ok = dxy < 0.10 and abs(dz) < 0.03 and tilt < 5.0
            note = f'dxy={dxy*1000:.0f}mm dz={dz*1000:.0f}mm tilt={tilt:.1f}deg'
            self.diag['place_check'] = {'ok': ok, 'dxy_mm': round(dxy * 1000, 1), 'dz_mm': round(dz * 1000, 1),
                                        'tilt_deg': round(tilt, 2), 'xyz': [round(float(v), 4) for v in bp]}
            self._write_diag()
            print(f'[coop_runner] 안착 검사 {"통과" if ok else "실패"}: {note}', flush=True)
            return ok, note
        except Exception as exc:  # noqa: BLE001
            return False, f'검사 예외: {exc}'

    def _check_drop(self, ctx: dict):
        z_top = ctx.get('bumper_z_top')
        if z_top is None or self.drop_guard_dz <= 0.0:
            return
        bp, _ = self._bumper_pose(ctx)
        if bp is not None and float(bp[2]) < z_top - self.drop_guard_dz:
            raise RuntimeError(
                f'운반 중 범퍼 이탈 감지 (z={bp[2]:.3f}m < 들기 직후 {z_top:.3f}m - {self.drop_guard_dz:.2f}m)'
            )

    def step(self):
        """렌더 루프 틱: ROS 메시지 수신 및 신규 협동 작업 활성화만 처리한다."""
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=0.0)

        if self._active is None:
            if not self._queue:
                return
            cid, mode, task_id, lid, fid, pickup_loc, recv_loc, lhome, fhome = self._queue.pop(0)
            if cid in self._stops:
                self._emit_done(cid, False, True, True, True, True, '실행 전 취소 확인')
                return
            if lid not in self.arms_by_name or fid not in self.arms_by_name:
                self._emit_done(cid, False, True, True, True, True, f'없는 로봇 ID: {lid},{fid}')
                return
            try:
                pickup_st, recv_st = self._resolve_stands(pickup_loc, recv_loc)
            except ValueError as exc:
                self._emit_done(cid, False, True, True, True, True, str(exc))
                return
            try:
                L = self._get_handle(lid)
                F = self._get_handle(fid)
            except Exception as exc:  # noqa: BLE001
                self._emit_done(cid, False, True, True, True, True, f'로봇 핸들 초기화 실패: {exc}')
                return

            self.arms_by_name[lid].coop_locked = True
            self.arms_by_name[fid].coop_locked = True
            if hasattr(self.arms_by_name[lid].motion, 'coop_paused'):
                self.arms_by_name[lid].motion.coop_paused = True
            if hasattr(self.arms_by_name[fid].motion, 'coop_paused'):
                self.arms_by_name[fid].motion.coop_paused = True
            suspended_graphs = self._suspend_graph_actuation((lid, fid))

            bcfg = ((self.cfg.get('unified_env') or {}).get('bumper_transport') or {})
            bpath = bcfg.get('bumper_rb_prim') or bcfg.get('bumper_prim', '/World/coop_bumper')
            bp_pose = None if self._marker_mode() else world_pose(bpath)
            if bp_pose is not None:
                bp_xy, bp_yaw = bp_pose[0][:2], _yaw_from_quat(bp_pose[1])
            else:
                bp_xy = np.asarray(pickup_st['xy'], float)[:2]
                bp_yaw = math.radians(float(pickup_st.get('station_yaw_deg', 90.0)) - 180.0)

            # PR #36 compute_adaptive_flank_goals: Leader 좌측, Follower 우측
            goal_L, goal_F = compute_adaptive_flank_goals(bp_xy, bp_yaw, half_flank_m=self.gather_half_flank, setback_m=0.62)
            st_yaw = float(goal_L[2])
            use_nav2 = (mode == 'start_nav2')
            cy = self._corridor_xy()[1]

            if use_nav2:
                # Nav2(/<rid>/move_to)가 이미 집결 대기 지점(coop_stage_*)까지 주행 완료 → 횡방향/자세 정렬 후 직선 정밀 도킹 수행
                gather_wps = [
                    ((goal_L[0], goal_L[1] - 0.55, st_yaw), (goal_F[0], goal_F[1] - 0.55, st_yaw)),
                    ((goal_L[0], goal_L[1], st_yaw), (goal_F[0], goal_F[1], st_yaw)),
                ]
                init_spd, init_tol = 0.45, 0.04
            else:
                gather_wps = [
                    ((goal_L[0], cy, math.pi / 2.0), (goal_F[0], cy, math.pi / 2.0)),
                    ((goal_L[0], goal_L[1] - 1.20, st_yaw), (goal_F[0], goal_F[1] - 1.20, st_yaw)),
                    ((goal_L[0], goal_L[1], st_yaw), (goal_F[0], goal_F[1], st_yaw)),
                ]
                init_spd, init_tol = self.free_gather_v, 0.08

            self._active = {
                'cid': cid,
                'use_nav2': use_nav2,
                'task_id': task_id,
                'L': L,
                'F': F,
                'suspended_graphs': suspended_graphs,
                'bpath': bpath,
                'lhome': self._homes.get(lhome, tuple(L.rcfg['spawn'])),
                'fhome': self._homes.get(fhome, tuple(F.rcfg['spawn'])),
                'pickup_st': pickup_st,
                'recv_st': recv_st,
                'st_yaw': st_yaw,
                'stage_name': 'gather_drive',
                'wp_idx': 0,
                'gather_wps': gather_wps,
                'drv_L': MecanumFormationDriver(gather_wps[0][0][:2], gather_wps[0][0][2], v_max=init_spd, w_max=0.85, pos_tol_m=init_tol),
                'drv_F': MecanumFormationDriver(gather_wps[0][1][:2], gather_wps[0][1][2], v_max=init_spd, w_max=0.85, pos_tol_m=init_tol),
                'at_pickup': True,
                't_stage': time.monotonic(),
                'sim_t0': float(self.world.current_time),
            }
            if os.environ.get('COOP_FAST_START', '0') == '1' and not use_nav2:
                # 시험 시간 단축용: 주행(gather_drive)을 건너뛰고 집결 최종 자세로 순간 이동한 뒤 시작한다
                for _rb, _goal in ((L, gather_wps[-1][0]), (F, gather_wps[-1][1])):
                    self._teleport_base(_rb, np.asarray(_goal[:2], float), float(_goal[2]))
                self._active['wp_idx'] = len(gather_wps) - 1
                gL, gF = gather_wps[-1]
                self._active['drv_L'] = MecanumFormationDriver(gL[:2], gL[2], v_max=0.45, w_max=0.85, pos_tol_m=0.025)
                self._active['drv_F'] = MecanumFormationDriver(gF[:2], gF[2], v_max=0.45, w_max=0.85, pos_tol_m=0.025)
                self._active['_fast_wait'] = self._ticks(0.5)     # 순간 이동 후 텐서 자세가 갱신될 때까지 대기할 물리 스텝
                print('[coop_runner] COOP_FAST_START: 주행 생략, 집결 최종 자세로 이동', flush=True)
            if not use_nav2:
                self._emit_phase(cid, PHASE_GATHERING)
            return

        if not self._physics_attached:
            self.step_physics(float(self.world.get_physics_dt()))

    def step_physics(self, dt: float):
        """매 물리 서브스텝마다 호출되어 무진동 관절 보간·폐쇄사슬 IK·메카넘 제어를 수행한다."""
        ctx = self._active
        if ctx is None:
            return
        self._tick += 1
        self._ik_due = (self._tick % self.ik_div == 0)
        self._snap_service()
        self._gif_service(ctx)
        cid = ctx['cid']
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']

        if cid in self._stops and ctx['stage_name'] != 'stopping':
            ctx['stage_name'] = 'stopping'
            ctx['t_stage'] = time.monotonic()
            L.stop_wheels()
            F.stop_wheels()
            L.hold_current_arm()
            F.hold_current_arm()
            self._emit_phase(cid, PHASE_STOPPING, False, False)

        try:
            self._step_active(ctx, float(dt))
            if self._active is ctx and ctx['stage_name'] != 'transport':
                self._trace(ctx, L, F, float(self.world.current_time))
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            L.stop_wheels()
            F.stop_wheels()
            at_pickup = bool(ctx.get('at_pickup', False))
            self._cleanup_active(ctx)
            self._emit_done(cid, False, True, True, False, at_pickup, f'협동 실행 예외: {exc}')

    def _suspend_graph_actuation(self, robot_names) -> list:
        """Disconnect OmniGraph wheel writer during pure-mecanum cooperative runs so cmd_vel=0 never fights wheels."""
        suspended = []
        try:
            import omni.graph.core as og
            import omni.usd
            stage = omni.usd.get_context().get_stage()
            if stage is None:
                return suspended
            for rid in robot_names:
                graph_path = self.arms_by_name[rid].rcfg.get('graph')
                if not graph_path:
                    continue
                graph_prim = stage.GetPrimAtPath(graph_path)
                if not graph_prim or not graph_prim.IsActive():
                    continue
                path = f'{graph_path}/Actuation.inputs:execIn'
                dest = stage.GetAttributeAtPath(path)
                sources = dest.GetConnections() if dest else []
                if len(sources) != 1:
                    continue
                src_attr = og.Controller.attribute(str(sources[0]))
                dst_attr = og.Controller.attribute(path)
                if src_attr.is_valid() and dst_attr.is_valid():
                    og.Controller.disconnect(src_attr, dst_attr, update_usd=False, undoable=False)
                    suspended.append((rid, src_attr, dst_attr))
                    print(f'[coop_runner] {rid} OmniGraph wheel actuation 일시 분리 ({path})', flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f'[coop_runner] OmniGraph actuation 분리 건너뜀: {exc}', flush=True)
        return suspended

    def _restore_graph_actuation(self, suspended: list):
        if not suspended:
            return
        try:
            import omni.graph.core as og
            for rid, src_attr, dst_attr in suspended:
                if src_attr.is_valid() and dst_attr.is_valid():
                    og.Controller.connect(src_attr, dst_attr, update_usd=False, undoable=False)
                    print(f'[coop_runner] {rid} OmniGraph wheel actuation 복구 완료', flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f'[coop_runner] OmniGraph actuation 복구 경고: {exc}', flush=True)

    def _cleanup_active(self, ctx: dict):
        L, F = ctx['L'], ctx['F']
        L.stop_wheels()
        F.stop_wheels()
        self._restore_graph_actuation(ctx.pop('suspended_graphs', []))
        self.arms_by_name[L.name].coop_locked = False
        self.arms_by_name[F.name].coop_locked = False
        if hasattr(self.arms_by_name[L.name].motion, 'coop_paused'):
            self.arms_by_name[L.name].motion.coop_paused = False
        if hasattr(self.arms_by_name[F.name].motion, 'coop_paused'):
            self.arms_by_name[F.name].motion.coop_paused = False
        self.arms_by_name[L.name]._start_home()
        self.arms_by_name[F.name]._start_home()
        self._active = None
        if self._trace_f is not None:
            self._trace_f.flush()

    # ── 실행 중 사진 (COOP_SNAP_DIR 지정 시) ─────────────────────────────
    def _snap_request(self, ctx: dict, name: str, eye, at):
        if not self.snap_dir or name in self._snap_done:
            return
        self._snap_done.add(name)
        self._snap_queue.append({'name': name, 'eye': np.asarray(eye, float), 'at': np.asarray(at, float), 't': None})

    def _snap_service(self):
        if not self._snap_queue:
            return
        job = self._snap_queue[0]
        try:
            if job['t'] is None:
                import omni.replicator.core as rep
                from pxr import Gf, UsdGeom
                import omni.usd as _ou
                stage = _ou.get_context().get_stage()
                path = '/World/_coop_snap_cam'
                cam = UsdGeom.Camera.Get(stage, path)
                if not cam or not cam.GetPrim().IsValid():
                    cam = UsdGeom.Camera.Define(stage, path)
                    cam.CreateFocalLengthAttr(18.0)
                    cam.CreateHorizontalApertureAttr(20.955)
                    cam.CreateVerticalApertureAttr(20.955 * 800 / 1280)
                    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
                    UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()
                m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, job['eye'])), Gf.Vec3d(*map(float, job['at'])),
                                            Gf.Vec3d(0, 0, 1)).GetInverse()
                UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()[0].Set(m)
                if self._snap_rp is None:
                    self._snap_rp = rep.create.render_product(path, (1280, 800))
                    self._snap_ann = rep.AnnotatorRegistry.get_annotator('rgb')
                    self._snap_ann.attach(self._snap_rp)
                job['t'] = self._tick
            elif self._tick - job['t'] >= self._ticks(1.0):  # RTX 수렴
                from PIL import Image
                data = np.asarray(self._snap_ann.get_data())
                if data.size:
                    os.makedirs(self.snap_dir, exist_ok=True)
                    f = os.path.join(self.snap_dir, f"{job['name']}.png")
                    Image.fromarray(data[:, :, :3].astype(np.uint8)).save(f)
                    print(f'[coop_runner] 사진 저장: {f}', flush=True)
                self._snap_queue.pop(0)
        except Exception as exc:  # noqa: BLE001  사진 실패는 기능을 멈추지 않는다
            print(f"[coop_runner] 사진 실패({job['name']}): {exc}", flush=True)
            self._snap_queue.pop(0)

    # ── 마커 인식 (손목 D455 · ArUco) ─────────────────────────────────
    def _hcfg(self) -> dict:
        return ((((self.cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('handles')) or {})

    def _marker_mode(self) -> bool:
        h = self._hcfg()
        return (self.perception == 'marker' and h.get('enabled', False) and os.environ.get('COOP_HANDLES', '1') != '0'
                and bool((h.get('marker') or {}).get('enabled', True)) and 'marker_layout' in h)

    def _cam_rp(self, robot):
        """카메라 prim 별 렌더 프로덕트·어노테이터를 한 번만 만들어 재사용한다.
        촬영마다 만들고 부수면 RTX 가 그때마다 새 뷰를 구성해 뷰포트 조명이 깜빡인다."""
        import omni.replicator.core as rep
        from pxr import UsdGeom as _UsdGeom
        cache = self.__dict__.setdefault('_rp_cache', {})
        path = self._cam_prim(robot)
        if path not in cache:
            cam = _UsdGeom.Camera(self._cam_pose(robot)[2])
            f_mm = float(cam.GetFocalLengthAttr().Get())
            hap = float(cam.GetHorizontalApertureAttr().Get())
            vap = float(cam.GetVerticalApertureAttr().Get())
            W = 1280
            H = int(round(W * vap / hap))
            fx = W * f_mm / hap
            K = np.array([[fx, 0, W / 2.0], [0, fx, H / 2.0], [0, 0, 1.0]])
            rp = rep.create.render_product(path, (W, H))
            a_rgb = rep.AnnotatorRegistry.get_annotator('rgb')
            a_dep = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
            a_rgb.attach(rp)
            a_dep.attach(rp)
            cache[path] = (rp, a_rgb, a_dep, K)
        return cache[path]

    @staticmethod
    def _cam_prim(robot) -> str:
        wrist = load_common('manipulation/observation_profiles.yaml')['wrist']
        return f'{robot.prim_path}/{wrist["prim_suffix"]}'

    def _cam_pose(self, robot):
        """카메라 월드 자세 (OpenCV 광학 축). 팔이 정지한 상태에서 읽는다 (로봇 기구학 + 몸통 위치)."""
        from pxr import Usd as _Usd, UsdGeom as _UsdGeom
        import omni.usd as _ou
        prim = _ou.get_context().get_stage().GetPrimAtPath(self._cam_prim(robot))
        M = _UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(_Usd.TimeCode.Default())
        A = np.array([[M[i][j] for j in range(4)] for i in range(4)], float)
        R_usd = A[:3, :3].T.copy()
        R_usd /= np.linalg.norm(R_usd, axis=0, keepdims=True)
        return R_usd @ np.diag([1.0, -1.0, -1.0]), A[3, :3].copy(), prim

    def _stand_prior(self, ctx: dict):
        """거치대 설정값(작업장 배치)만으로 잡은 범퍼 루트 사전 자세 (GT 아님)."""
        mk = self._hcfg().get('marker') or {}
        pst = ctx['pickup_st']
        yaw_b = math.radians(float(pst.get('station_yaw_deg', 90.0)) - 180.0)
        R0 = np.array([[math.cos(yaw_b), -math.sin(yaw_b), 0], [math.sin(yaw_b), math.cos(yaw_b), 0], [0, 0, 1]])
        o0 = np.array([float(pst['xy'][0]), float(pst['xy'][1]),
                       float(pst.get('top_z', 0.25)) + 0.005 + float(mk.get('prior_root_z_above_stand_m', 0.20))])
        return o0, R0

    def _aim_camera(self, robot, p_cam: np.ndarray, target: np.ndarray):
        """카메라를 p_cam 에 두고 target 을 보게 하는 팔 관절각 (화면 위 = 대략 월드 위). 실패 시 None."""
        R_cv, p_c, _ = self._cam_pose(robot)
        p_t, R_t = robot.tcp_pose_world()
        r_cam = R_t.T @ (p_c - p_t)
        Rc_in_t = R_t.T @ R_cv
        z = np.asarray(target, float) - np.asarray(p_cam, float)
        z /= np.linalg.norm(z)
        x = np.cross(z, np.array([0.0, 0.0, 1.0]))
        if np.linalg.norm(x) < 1e-6:
            x = np.array([1.0, 0.0, 0.0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        Rt = np.column_stack([x, y, z]) @ Rc_in_t.T
        q, ok = robot.solve_ik_tcp(np.asarray(p_cam, float) - Rt @ r_cam, Rt, warm_start=robot.get_arm_q())
        return q if ok else None

    def _start_survey(self, ctx: dict, sim_now: float):
        """리더 손목 카메라를 들어 픽업 거치대 쪽 범퍼 전체를 비스듬히 내려다보게 한다 (AI 분할 촬영용)."""
        L = ctx['L']
        o0, _ = self._stand_prior(ctx)
        target = np.array([o0[0], o0[1], o0[2] + 0.1])
        sh = L.shoulder_world()
        dh = target[:2] - sh[:2]
        dh /= np.linalg.norm(dh)
        q = None
        for ahead, hz in ((0.25, 1.65), (0.10, 1.70), (0.40, 1.60), (0.55, 1.55)):
            p_cam = np.array([sh[0] + ahead * dh[0], sh[1] + ahead * dh[1], hz])
            q = self._aim_camera(L, p_cam, target)
            if q is not None:
                break
        if q is None:
            raise RuntimeError('범퍼 촬영 자세 IK 실패')
        ctx['survey'] = {'q': q, 'p_cam': p_cam.tolist(), 'target': target.tolist()}
        print(f'[coop_runner] 범퍼 촬영 자세: 카메라 {np.round(p_cam, 2).tolist()} → 거치대 {np.round(target, 2).tolist()}', flush=True)
        ctx['stage_name'] = 'survey_move'
        ctx['sim_t0'] = sim_now

    def _survey_step(self, ctx: dict):
        """촬영 → seg13 분할(별도 프로세스) → 깊이로 3D → 범퍼 대략 자세. 완료 시 (o, R), 진행 중 None."""
        import subprocess
        import tempfile
        import omni.replicator.core as rep
        from pxr import UsdGeom as _UsdGeom
        sv = ctx['survey']
        L = ctx['L']
        if 'rp' not in sv:
            sv['rp'], sv['a_rgb'], sv['a_dep'], sv['K'] = self._cam_rp(L)
            sv['tick'] = self._tick
            return None
        if 'proc' not in sv:
            if self._tick - sv['tick'] < self._ticks(1.0):
                return None
            import cv2
            rgb = np.asarray(sv['a_rgb'].get_data())[:, :, :3].astype(np.uint8)
            sv['depth'] = np.asarray(sv['a_dep'].get_data()).astype(np.float32)
            sv['R_cv'], sv['p_cam'], _ = self._cam_pose(L)
            d = self.snap_dir or tempfile.mkdtemp(prefix='coop_seg_')
            os.makedirs(d, exist_ok=True)
            sv['rgb_path'] = os.path.join(d, '0_survey_rgb.png')
            sv['depth_path'] = os.path.join(d, '0_survey_depth.npy')
            sv['mask_path'] = os.path.join(d, '0_survey_mask.npz')
            cv2.imwrite(sv['rgb_path'], cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            np.save(sv['depth_path'], sv['depth'])
            env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH')}
            sv['proc'] = subprocess.Popen(
                [self.seg_python, str(COOP_DIR / 'seg_bumper_infer.py'),
                 '--rgb', sv['rgb_path'], '--depth', sv['depth_path'], '--out', sv['mask_path']],
                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            sv['t_proc'] = time.monotonic()
            return None
        if sv['proc'].poll() is None:
            if time.monotonic() - sv['t_proc'] > 60.0:
                sv['proc'].kill()
                raise RuntimeError('범퍼 AI 분할 시간 초과')
            return None
        out = sv['proc'].stdout.read()
        if sv['proc'].returncode != 0 or not os.path.exists(sv['mask_path']):
            raise RuntimeError(f'범퍼 AI 분할 실패: {out[-400:]}')
        z = np.load(sv['mask_path'], allow_pickle=False)
        mask, conf = z['mask'].astype(bool), float(z['conf'])
        info = {'conf': round(conf, 3), 'mask_px': int(mask.sum()), 'wall_s': round(time.monotonic() - sv['t_proc'], 2),
                'meta': json.loads(str(z['meta']))}
        if mask.sum() < 500:
            return self._survey_fallback(ctx, info, 'front_bumper 못 찾음')
        # 가장 큰 연결 영역만 (자기 그리퍼 손가락 등에 묻은 작은 조각 제거)
        import cv2
        n_cc, lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
        if n_cc > 2:
            keep = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            info['cc_dropped_px'] = int(mask.sum() - stats[keep, cv2.CC_STAT_AREA])
            mask = lab == keep
        # 마스크 픽셀 + 깊이 → 월드 점
        K, dep = sv['K'], sv['depth']
        vs, us = np.nonzero(mask)
        sel = np.linspace(0, len(us) - 1, min(len(us), 6000)).astype(int)
        us, vs = us[sel], vs[sel]
        zc = dep[vs, us]
        ok = np.isfinite(zc) & (zc > 0.1) & (zc < 6.0)
        us, vs, zc = us[ok], vs[ok], zc[ok]
        pc = np.stack([(us - K[0, 2]) / K[0, 0] * zc, (vs - K[1, 2]) / K[1, 1] * zc, zc], axis=1)
        pw = pc @ np.asarray(sv['R_cv']).T + np.asarray(sv['p_cam'])
        top = float(ctx['pickup_st'].get('top_z', 0.25))
        # 거치대·바닥 제외, 범퍼가 있을 수 있는 높이(거치대 위 0.85m 이하)만, 카메라 0.4m 이내(자기 그리퍼) 제외
        pw = pw[(pw[:, 2] > top + 0.03) & (pw[:, 2] < top + 0.85) & (zc[:len(pw)] > 0.4)]
        # 보관대에 범퍼가 여러 줄로 있다 → 집을 거치대(맨 앞) 둘레의 점만 쓴다. 뒷줄을 잡았으면 거치대 설정값으로 진행
        st_xy = np.asarray(ctx['pickup_st']['xy'], float)
        st_yaw = math.radians(float(ctx['pickup_st'].get('station_yaw_deg', 90.0)))
        rel = pw[:, :2] - st_xy
        ahead = rel @ np.array([math.cos(st_yaw), math.sin(st_yaw)])
        side = rel @ np.array([math.sin(st_yaw), -math.cos(st_yaw)])
        pw = pw[(np.abs(ahead) < 0.55) & (np.abs(side) < 1.2)]
        if len(pw) < 200:
            return self._survey_fallback(ctx, info, f'맨 앞 거치대 둘레 3D 점 부족 ({len(pw)})')
        xy = pw[:, :2]
        c = xy.mean(axis=0)
        ev, evec = np.linalg.eigh(np.cov((xy - c).T))
        u = np.array([evec[0, 1], evec[1, 1], 0.0])         # 가장 긴 방향 = 범퍼 긴 축
        _, R_st = self._stand_prior(ctx)
        if np.dot(u, R_st[:, 1]) < 0:                        # 부호만 설정값 쪽으로 (손잡이 좌우는 마커 ID 로 다시 확인)
            u = -u
        x = np.cross(u, np.array([0.0, 0.0, 1.0]))
        pu = (pw[:, :2] - c) @ u[:2]
        lo, hi = np.percentile(pu, [2, 98])
        zmax = float(np.percentile(pw[:, 2], 99))
        topm = pw[pw[:, 2] > zmax - 0.05]                    # 윗 테두리 점 → 앞뒤(x) 중심
        cx = float(np.mean((topm[:, :2] - c) @ x[:2])) if len(topm) > 20 else 0.0
        o_xy = c + 0.5 * (lo + hi) * u[:2] + cx * x[:2]
        z_top_root = float(self._hcfg().get('marker', {}).get('bumper_top_z_root_m', 0.333))
        o = np.array([o_xy[0], o_xy[1], zmax - z_top_root])
        R = np.column_stack([x, u, np.array([0.0, 0.0, 1.0])])
        info.update({'n_points': int(len(pw)), 'length_seen_m': round(float(hi - lo), 3),
                     'prior_root': [round(float(v), 4) for v in o],
                     'prior_yaw_deg': round(math.degrees(math.atan2(x[1], x[0])), 2)})
        try:   # 평가용 GT 비교 (계획 미사용)
            from pxr import Usd as _Usd
            import omni.usd as _ou
            rpath = (((self.cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('bumper_prim', '/World/coop_bumper'))
            prim = _ou.get_context().get_stage().GetPrimAtPath(rpath)
            M = _UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(_Usd.TimeCode.Default())
            t = M.ExtractTranslation()
            gx = np.array([M[0][0], M[0][1]], float)     # 루트 x 축의 월드 방향 (행벡터 규약)
            info['eval_prior_err_xyz_mm'] = [round(float(v) * 1000, 1) for v in (o - np.array([t[0], t[1], t[2]]))]
            dyaw = math.degrees(math.atan2(x[1], x[0]) - math.atan2(gx[1], gx[0]))
            info['eval_prior_yaw_err_deg'] = round((dyaw + 180.0) % 360.0 - 180.0, 2)
        except Exception:  # noqa: BLE001
            pass
        if self.snap_dir:
            try:
                import cv2
                img = cv2.imread(sv['rgb_path'])
                ov = img.copy()
                ov[mask] = (0.5 * ov[mask] + 0.5 * np.array([0, 200, 255])).astype(np.uint8)
                cv2.imwrite(os.path.join(self.snap_dir, '0_survey_seg.png'), ov)
            except Exception:  # noqa: BLE001
                pass
        self.diag['bumper_seg'] = info
        self._write_diag()
        print(f"[coop_runner] 범퍼 AI 포착: conf={conf:.3f} 점 {len(pw)}개 보인 길이 {hi - lo:.2f}m "
              f"사전 자세 {info['prior_root']} yaw {info['prior_yaw_deg']}° GT 대비 {info.get('eval_prior_err_xyz_mm')}mm", flush=True)
        return o, R

    def _survey_fallback(self, ctx: dict, info: dict, reason: str):
        """AI 포착 실패 시 거치대 설정값 사전 자세로 진행 (GT 아님) · diag 에 기록."""
        info['fallback'] = f'stand_config ({reason})'
        self.diag['bumper_seg'] = info
        self._write_diag()
        print(f'[coop_runner] 범퍼 AI 포착 실패({reason}) → 거치대 설정값으로 마커 위치 짐작', flush=True)
        ctx['seg_fallback'] = True
        return self._stand_prior(ctx)

    def _start_observe(self, ctx: dict, sim_now: float, prior=None):
        """사전 자세(AI 포착 또는 거치대 설정값)로 마커 위치를 짐작하고, 손목 카메라가 마커를 내려다보는 관측 자세로 보낸다."""
        L, F = ctx['L'], ctx['F']
        h = self._hcfg()
        lay = h['marker_layout']
        mk = h.get('marker') or {}
        o0, R0 = prior if prior is not None else self._stand_prior(ctx)
        self.diag['marker_prior_source'] = ('stand_config_fallback' if ctx.get('seg_fallback') else 'seg13_ai') \
            if prior is not None else 'stand_config'
        prior = {}
        for side, sgn in (('neg', -1.0), ('pos', 1.0)):
            cx, cz = lay[side]['center_root']
            prior[side] = o0 + R0 @ np.array([cx, sgn * float(lay['y_abs']), cz])
        sh_L = L.shoulder_world()
        sides = ('neg', 'pos') if np.linalg.norm(prior['neg'][:2] - sh_L[:2]) <= np.linalg.norm(prior['pos'][:2] - sh_L[:2]) \
            else ('pos', 'neg')
        D0 = float(mk.get('observe_dist_m', 0.42))
        obs = {}
        for slot, robot, side in (('L', L, sides[0]), ('F', F, sides[1])):
            obs[slot] = self._observe_pose(robot, prior[side], R0, D0)
            obs[slot]['side'] = side
        ctx['obs_R0'] = R0
        ctx['obs_D0'] = D0
        ctx['obs'] = obs
        self.diag['marker_observe'] = {k: {kk: (vv if not isinstance(vv, np.ndarray) else [round(float(x), 4) for x in vv])
                                           for kk, vv in v.items() if kk != 'q'} for k, v in obs.items()}
        print(f"[coop_runner] 마커 관측 자세: L→{obs['L']['side']} F→{obs['F']['side']} "
              f"거리 {obs['L']['dist']:.2f}/{obs['F']['dist']:.2f}m 카메라축(tcp)={obs['L']['cam_axis_in_tcp']}", flush=True)
        ctx['stage_name'] = 'observe_move'
        ctx['obs_phase'] = 0
        ctx['sim_t0'] = sim_now

    def _observe_pose(self, robot, m: np.ndarray, R0: np.ndarray, D0: float) -> dict:
        """카메라 광축이 점 m 을 지나고 m 에서 D 만큼 떨어지게 하는 팔 관절각."""
        R_cv, p_cam, _ = self._cam_pose(robot)
        p_t, R_t = robot.tcp_pose_world()
        r_cam = R_t.T @ (p_cam - p_t)
        Rc_in_t = R_t.T @ R_cv
        best = None
        for D in (D0, D0 + 0.08, D0 - 0.06):
            for sgn in (1.0, -1.0):
                x_g = sgn * R0[:, 0]
                z_g = np.array([0.0, 0.0, -1.0])
                Rt = robot.tcp_rot_for_canonical_grasp(np.column_stack([x_g, np.cross(z_g, x_g), z_g]))
                zc = (Rt @ Rc_in_t)[:, 2]
                p_tcp = (m - D * zc) - Rt @ r_cam
                for seed_q in (robot.get_arm_q(), _GRASP_SEED_Q):
                    q, ok = robot.solve_ik_tcp(p_tcp, Rt, warm_start=seed_q)
                    if ok:
                        # 손목 분기(J5 부호)를 통일: J5>0 분기는 q_hi(J5<0)·파지 자세와 달라 하강 중 손목이 통째로 뒤집힌다
                        cost = float(np.abs(q - robot.get_arm_q()).sum()) + (6.0 if q[4] > 0.0 else 0.0)
                        if best is None or cost < best[0]:
                            best = (cost, q, D, sgn)
            if best is not None:
                break
        if best is None:
            raise RuntimeError(f'마커 관측 자세 IK 실패 ({robot.name})')
        # 접근 경로: 관측 자세 바로 위(+hi_m)를 먼저 지난 뒤 수직으로 내려간다 (관절 직선 보간이 손을 범퍼 높이까지 끌어내리는 것을 방지)
        q_hi = None
        hi_m = float(self._hcfg().get('marker', {}).get('observe_approach_hi_m', 0.30))
        if hi_m > 0:
            D_b = best[2]
            Rt_b = robot.tcp_rot_for_canonical_grasp(np.column_stack([best[3] * R0[:, 0], np.cross(np.array([0.0, 0.0, -1.0]), best[3] * R0[:, 0]), np.array([0.0, 0.0, -1.0])]))
            zc_b = (Rt_b @ Rc_in_t)[:, 2]
            for h in (hi_m, 0.6 * hi_m, 0.35 * hi_m):
                p_hi = (m - D_b * zc_b) - Rt_b @ r_cam + np.array([0.0, 0.0, h])
                q_try, ok_hi = robot.solve_ik_tcp(p_hi, Rt_b, warm_start=best[1])
                if ok_hi:
                    q_hi = q_try
                    break
        return {'q': best[1], 'q_hi': q_hi, 'prior': np.asarray(m, float), 'dist': best[2],
                'cam_axis_in_tcp': [round(float(v), 3) for v in Rc_in_t[:, 2]],
                'cam_offset_in_tcp_m': [round(float(v), 4) for v in r_cam]}

    def _observe_capture(self, ctx: dict) -> bool:
        """손목 카메라 2대 촬영 → 마커 인식 → 범퍼 자세 추정. 완료 시 True."""
        import omni.replicator.core as rep
        from pxr import UsdGeom as _UsdGeom
        from marker_perception import detect_marker, estimate_bumper, rb_pose_from_root, rotm_to_quat_wxyz
        h = self._hcfg()
        lay = h['marker_layout']
        obs = ctx['obs']
        if 'settled' not in obs:
            # 명령 궤적 완료 ≠ 실제 정지: 실측 관절각이 관측 자세에 붙은 뒤 촬영 (흔들리는 중 촬영하면 영상·카메라 자세 불일치)
            err = max(float(np.max(np.abs(ctx['L'].get_arm_q() - obs['L']['q']))),
                      float(np.max(np.abs(ctx['F'].get_arm_q() - obs['F']['q']))))
            obs.setdefault('settle_t0', self._tick)
            waited = (self._tick - obs['settle_t0']) / self.physics_hz
            if err > 0.002 and waited < 5.0:
                return False
            obs['settled'] = {'joint_err_rad': round(err, 5), 'wait_s': round(waited, 2)}
            ctx['obs_tick'] = self._tick     # 정지 확인 후부터 렌더 수렴 대기
            self.diag.setdefault('marker_settle', obs['settled'])
        if 'rp' not in obs:
            obs['rp'] = {slot: self._cam_rp(ctx[slot]) for slot in ('L', 'F')}
            ctx['obs_tick'] = self._tick
            return False
        if self._tick - ctx['obs_tick'] < self._ticks(1.0):  # RTX 수렴
            return False
        det, info = {}, {}
        for slot in ('L', 'F'):
            robot = ctx[slot]
            side = obs[slot]['side']
            rp, a_rgb, a_dep, K = obs['rp'][slot]
            rgb = np.asarray(a_rgb.get_data())
            dep = np.asarray(a_dep.get_data()).astype(np.float32)
            R_cv, p_cam, _ = self._cam_pose(robot)
            d = None
            if rgb.size:
                # 사전 자세의 좌우가 틀렸을 수 있으므로 두 ID 모두 찾고, 찾은 ID 로 좌우를 정한다
                for sd in (side, 'pos' if side == 'neg' else 'neg'):
                    d = detect_marker(rgb, dep if dep.size else None, K, R_cv, p_cam, int(lay[sd]['id']), float(lay[sd]['size_m']))
                    if d is not None:
                        side = sd
                        break
            info[slot] = {'side': side, 'found': d is not None, 'img_shape': list(rgb.shape)}
            if d is not None:
                det[side] = d
                info[slot].update({k: d[k] for k in ('reproj_px', 'pnp_z_m', 'depth_z_m')})
            if self.snap_dir and rgb.size:
                try:
                    import cv2
                    img = np.ascontiguousarray(rgb[:, :, :3]).astype(np.uint8).copy()
                    if d is not None:
                        c = np.asarray(d['corners_px'], np.int32)
                        cv2.polylines(img, [c], True, (0, 255, 0), 3)
                        cv2.circle(img, tuple(c[0]), 7, (255, 0, 0), -1)
                    os.makedirs(self.snap_dir, exist_ok=True)
                    cv2.imwrite(os.path.join(self.snap_dir, f'0_wrist_{slot}_{side}_try{ctx["obs_try"]}.png'),
                                cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                except Exception as exc:  # noqa: BLE001
                    print(f'[coop_runner] 손목 사진 저장 실패: {exc}', flush=True)
        if len(det) < 2:
            ctx['obs_try'] += 1
            print(f'[coop_runner] 마커 인식 미완료 (시도 {ctx["obs_try"]}): {info}', flush=True)
            if ctx['obs_try'] >= 3:
                self.diag['marker_detect'] = info
                self._write_diag()
                raise RuntimeError(f'손잡이 마커 인식 실패: {info}')
            ctx['obs_tick'] = self._tick - self._ticks(0.5)
            return False
        px_off = {}
        for slot in ('L', 'F'):
            c = np.asarray(det[info[slot]['side']]['corners_px']).mean(axis=0)
            px_off[slot] = [round(float(c[0]), 1), round(float(c[1]), 1)]
        if not ctx.get('obs_refined'):
            ctx['obs_refined'] = True
            self.diag['marker_detect_pass1'] = {'per_cam': info, 'marker_center_px': px_off,
                                                'centers_w': {s: [round(float(v), 4) for v in det[s]['center_w']] for s in det}}
            need_recenter = False
            for slot in ('L', 'F'):
                h_px, w_px = info[slot]['img_shape'][:2]
                cx_px, cy_px = px_off[slot]
                if abs(cx_px - 0.5 * w_px) > 0.20 * w_px or abs(cy_px - 0.5 * h_px) > 0.22 * h_px:
                    need_recenter = True
            if need_recenter:
                # 마커가 화면 가장자리일 때만 수평 재겨냥 (이미 범퍼 위 관측 높이에 있으므로 +30cm q_hi 상하 왕복 생략)
                for slot in ('L', 'F'):
                    side = info[slot]['side']
                    o = self._observe_pose(ctx[slot], np.asarray(det[side]['center_w'], float), ctx['obs_R0'], ctx['obs_D0'])
                    o['q_hi'] = None
                    o['side'] = side
                    obs[slot] = o
                obs.pop('settled', None)
                obs.pop('settle_t0', None)
                ctx['obs_try'] = 0
                print(f'[coop_runner] 마커 1차 인식 가장자리 ({px_off}) → 수평 중앙 재겨냥', flush=True)
                ctx['stage_name'] = 'observe_move'
                ctx['obs_phase'] = 1
                ctx['sim_t0'] = float(self.world.current_time)
                return False
        info['marker_center_px'] = px_off
        del obs['rp']
        est = estimate_bumper(det, lay)
        R_rb, p_rb = rb_pose_from_root(est['R_root'], est['p_root'], np.asarray(lay['root_in_rb'], float))
        ctx['perc'] = {'necks': est['necks'], 'p_rb': p_rb, 'q_rb': rotm_to_quat_wxyz(R_rb)}
        # 평가용 GT 비교 (계획에는 쓰지 않음)
        gt = {}
        try:
            from pxr import Usd as _Usd
            import omni.usd as _ou
            stage = _ou.get_context().get_stage()
            for side in ('neg', 'pos'):
                prim = stage.GetPrimAtPath(f"{ctx['bpath']}/TransportHandle_{side}")
                t = _UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(_Usd.TimeCode.Default()).ExtractTranslation()
                gt[side] = np.array([t[0], t[1], t[2]], float)
        except Exception:  # noqa: BLE001
            gt = {}
        err = {s: round(float(np.linalg.norm(est['necks'][s] - gt[s])) * 1000, 1) for s in gt}
        err_xyz = {s: [round(float(v) * 1000, 1) for v in (est['necks'][s] - gt[s])] for s in gt}
        yaw_err = None
        if len(gt) == 2:
            u_gt = gt['pos'] - gt['neg']
            u_es = est['necks']['pos'] - est['necks']['neg']
            yaw_err = round(math.degrees(math.atan2(u_es[1], u_es[0]) - math.atan2(u_gt[1], u_gt[0])), 3)
        self.diag['marker_detect'] = {
            'per_cam': info, 'span_err_mm': round(est['span_err_mm'], 1),
            'xaxis_vs_u_deg': [round(v, 2) for v in est['xaxis_vs_u_deg']],
            'origin_disagree_mm': round(est['origin_disagree_mm'], 1),
            'neck_est': {s: [round(float(v), 4) for v in est['necks'][s]] for s in est['necks']},
            'eval_neck_err_mm': err, 'eval_neck_err_xyz_mm': err_xyz, 'eval_yaw_err_deg': yaw_err,
            'note': 'eval_* 는 시뮬 GT 와의 비교 (평가 전용, 계획에 미사용)',
        }
        self._write_diag()
        print(f"[coop_runner] 마커 인식 완료: 손잡이 간격 오차 {est['span_err_mm']:+.1f}mm, "
              f"GT 대비 목 위치 오차 {err} mm, 방향 오차 {yaw_err}°", flush=True)
        return True

    _GIF_STAGES = ('grasp_close', 'coop_lift', 'transport', 'dock_settle', 'seating', 'release_out')

    def _gif_service(self, ctx: dict):
        """범퍼를 따라가는 사선 카메라로 일정 간격 프레임을 저장한다 (실패해도 기능은 계속)."""
        if not self.gif_dir or ctx.get('stage_name') not in self._GIF_STAGES or ctx.get('plan') is None:
            return
        try:
            import omni.replicator.core as rep
            from pxr import Gf, UsdGeom
            import omni.usd as _ou
            bp, _ = self._bumper_pose(ctx)
            if bp is None:
                return
            plan = ctx['plan']
            u = np.asarray(plan.long_axis_world, float)
            v = np.asarray(plan.front_axis_world, float)
            if 'ft' in ctx:
                bL, _ = ctx['L'].base_xy_yaw()
                bF, _ = ctx['F'].base_xy_yaw()
                d = np.asarray(bF, float) - np.asarray(bL, float)
                th = math.atan2(d[1], d[0]) - ctx['ft'].theta_base0
                c, s_ = math.cos(th), math.sin(th)
                u = np.array([c * u[0] - s_ * u[1], s_ * u[0] + c * u[1], u[2]])
                v = np.array([c * v[0] - s_ * v[1], s_ * v[0] + c * v[1], v[2]])
            at = np.asarray(bp, float) + np.array([0, 0, 0.2])
            eye = at - 3.6 * v + 2.2 * u + np.array([0, 0, 2.2])
            # 카메라 흔들림 방지: 1차 저역 통과
            self._gif_eye = eye if self._gif_eye is None else self._gif_eye + 0.02 * (eye - self._gif_eye)
            stage = _ou.get_context().get_stage()
            path = '/World/_coop_gif_cam'
            cam = UsdGeom.Camera.Get(stage, path)
            if not cam or not cam.GetPrim().IsValid():
                cam = UsdGeom.Camera.Define(stage, path)
                cam.CreateFocalLengthAttr(16.0)
                cam.CreateHorizontalApertureAttr(20.955)
                cam.CreateVerticalApertureAttr(20.955 * 400 / 640)
                cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
                UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()
            if self._tick % self._ticks(1.0 / 30.0) == 0:  # 기존 카메라 갱신 주기 유지
                m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, self._gif_eye)), Gf.Vec3d(*map(float, at)),
                                            Gf.Vec3d(0, 0, 1)).GetInverse()
                UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()[0].Set(m)
            if self._gif_rp is None:
                self._gif_rp = rep.create.render_product(path, (640, 400))
                self._gif_ann = rep.AnnotatorRegistry.get_annotator('rgb')
                self._gif_ann.attach(self._gif_rp)
                return
            if self._tick % self.gif_every == 0:
                from PIL import Image
                data = np.asarray(self._gif_ann.get_data())
                if data.size:
                    os.makedirs(self.gif_dir, exist_ok=True)
                    Image.fromarray(data[:, :, :3].astype(np.uint8)).save(
                        os.path.join(self.gif_dir, f'f{self._gif_n:05d}_{ctx["stage_name"]}.jpg'), quality=88)
                    self._gif_n += 1
        except Exception as exc:  # noqa: BLE001
            print(f'[coop_runner] GIF 프레임 실패: {exc}', flush=True)
            self.gif_dir = ''

    def _snap_views(self, ctx: dict, name: str, mode: str):
        """범퍼 기준 시점: grip = 리더 손잡이 근접 · wide = 범퍼+두 로봇 사선."""
        if not self.snap_dir:
            return
        bp, _ = self._bumper_pose(ctx)
        plan = ctx.get('plan')
        if bp is None or plan is None:
            return
        u = np.asarray(plan.long_axis_world, float)
        v = np.asarray(plan.front_axis_world, float)
        th = 0.0
        if 'ft' in ctx:
            # 들기 이후 대형 회전만큼 축을 돌린다
            bL, _ = ctx['L'].base_xy_yaw()
            bF, _ = ctx['F'].base_xy_yaw()
            d = np.asarray(bF, float) - np.asarray(bL, float)
            th = math.atan2(d[1], d[0]) - ctx['ft'].theta_base0
        c, s_ = math.cos(th), math.sin(th)
        rot = lambda a: np.array([c * a[0] - s_ * a[1], s_ * a[0] + c * a[1], a[2]], float)
        u, v = rot(u), rot(v)
        bp = np.asarray(bp, float)
        if mode == 'grip':
            pL, _ = ctx['L'].tcp_pose_world()
            at = np.asarray(pL, float)
            eye = at - 0.9 * v - 0.5 * u + np.array([0, 0, 0.45])
        else:
            at = bp + np.array([0, 0, 0.25])
            eye = at - 3.2 * v + 1.6 * u + np.array([0, 0, 2.0])
        self._snap_request(ctx, name, eye, at)

    def _plan_handle_grasp(self, ctx: dict, L, F, v_front, hcfg: dict):
        """범퍼 운반 손잡이(TransportHandle_neg/pos) 목을 위에서 내려와 범퍼 두께 방향(v)으로 집는 자세."""
        bpath = ctx['bpath']
        hp = {}
        perc = ctx.get('perc')
        for side in (() if perc is not None else ('neg', 'pos')):
            # 주의: world_pose()(XFormPrim 래퍼)는 xformOp 를 다시 써서 실행 중 물리 뷰를 무효화한다 → USD 행렬만 읽는다
            from pxr import Usd as _Usd, UsdGeom as _UsdGeom
            import omni.usd as _ou
            prim = _ou.get_context().get_stage().GetPrimAtPath(f'{bpath}/TransportHandle_{side}')
            if not prim or not prim.IsValid():
                raise RuntimeError(f'운반 손잡이 prim 없음: {bpath}/TransportHandle_{side}')
            M = _UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(_Usd.TimeCode.Default())
            t = M.ExtractTranslation()
            hp[side] = np.array([t[0], t[1], t[2]], float)
        if perc is not None:
            hp = {k: np.asarray(v, float) for k, v in perc['necks'].items()}
        sh_L = L.shoulder_world()
        # 리더 어깨에 가까운 손잡이를 리더가 잡는다
        if np.linalg.norm(hp['neg'][:2] - sh_L[:2]) <= np.linalg.norm(hp['pos'][:2] - sh_L[:2]):
            hL, hF = hp['neg'], hp['pos']
        else:
            hL, hF = hp['pos'], hp['neg']
        dz_tcp = float(hcfg.get('tcp_dz_m', 0.010))
        pL = hL + np.array([0.0, 0.0, dz_tcp])
        pF = hF + np.array([0.0, 0.0, dz_tcp])
        v = np.asarray(v_front, float).copy()
        v[2] = 0.0
        v /= max(np.linalg.norm(v), 1e-9)
        z_g = np.array([0.0, 0.0, -1.0])
        best = None
        for sgn in (1.0, -1.0):
            x_g = sgn * v
            y_g = np.cross(z_g, x_g)
            Rc = np.column_stack([x_g, y_g, z_g])
            RL = L.tcp_rot_for_canonical_grasp(Rc)
            RF = F.tcp_rot_for_canonical_grasp(Rc)
            qL, okL = L.solve_ik_tcp(pL + np.array([0, 0, 0.16]), RL, warm_start=L.get_arm_q())
            qF, okF = F.solve_ik_tcp(pF + np.array([0, 0, 0.16]), RF, warm_start=F.get_arm_q())
            cost = float(np.abs(qL - L.get_arm_q()).sum() + np.abs(qF - F.get_arm_q()).sum())
            if okL and okF and (best is None or cost < best[0]):
                best = (cost, RL, RF, sgn)
        if best is None:
            raise RuntimeError('운반 손잡이 파지 IK 실패')
        self.diag['handle_plan'] = {'pL': [round(float(x), 4) for x in pL], 'pF': [round(float(x), 4) for x in pF],
                                    'close_sign': best[3], 'span_m': round(float(np.linalg.norm(pF - pL)), 4)}
        print(f"[coop_runner] 손잡이 파지 계획: span={np.linalg.norm(pF - pL):.3f}m 닫힘축 부호={best[3]:+.0f}", flush=True)
        return pL, pF, best[1], best[2]

    def _plan_wing_grasp(self, ctx: dict):
        """PR #36 검증 완료된 compute_optimal_wing_grasp (42mm 깊이 진입) 로 후방 개방 날개 양팔 파지 자세를 산출한다."""
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']
        perc = ctx.get('perc')
        if perc is not None:
            bp_gt, bq_gt = perc['p_rb'], perc['q_rb']       # 마커 인식 추정 자세 (변수명은 기존 유지)
        else:
            bp_gt, bq_gt = world_pose(ctx['bpath'])
        cad_local = self._get_cad_vertices()
        R_gt = _quat_to_rotm(bq_gt)
        pts_world = (R_gt @ cad_local.T).T + np.asarray(bp_gt, dtype=float)
        sh_L = L.shoulder_world()
        sh_F = F.shoulder_world()

        plan = compute_optimal_wing_grasp(
            pts_world,
            leader_shoulder_world=sh_L,
            follower_shoulder_world=sh_F,
            known_com_world=np.asarray(bp_gt, dtype=float),
            gripper_open_m=0.1185,
            lift_height_m=0.18,
        )
        if not plan.ok:
            plan = compute_optimal_dual_grasp(
                pts_world,
                leader_shoulder_world=sh_L,
                follower_shoulder_world=sh_F,
                known_com_world=np.asarray(bp_gt, dtype=float),
                gripper_open_m=0.1185,
                lift_height_m=0.18,
            )
        if not plan.ok:
            raise RuntimeError(f'범퍼 양팔 파지 계획 실패: {plan.reason}')

        pL = np.asarray(plan.p_leader_world, dtype=float)
        pF = np.asarray(plan.p_follower_world, dtype=float)
        RL = L.tcp_rot_for_canonical_grasp(np.asarray(plan.R_leader_world, dtype=float))
        RF = F.tcp_rot_for_canonical_grasp(np.asarray(plan.R_follower_world, dtype=float))
        v_front = np.asarray(plan.front_axis_world, dtype=float)
        stand_h = float(ctx['pickup_st'].get('top_z', 0.25))

        hcfg = (((self.cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('handles') or {})
        if hcfg.get('enabled', False) and os.environ.get('COOP_HANDLES', '1') != '0':
            pL, pF, RL, RF = self._plan_handle_grasp(ctx, L, F, v_front, hcfg)
            ctx['grasp_mode'] = 'handle'
            plan.reason = 'ok_handle'
            dz_pre = float(hcfg.get('approach_dz_m', 0.16))
            pL_pre = pL + np.array([0.0, 0.0, dz_pre])
            pF_pre = pF + np.array([0.0, 0.0, dz_pre])
            pL_over, pF_over = pL_pre.copy(), pF_pre.copy()
        elif plan.reason == 'ok_wing':
            pL_pre = pL + 0.14 * v_front
            pF_pre = pF + 0.14 * v_front
            pL_over = pL_pre.copy()
            pF_over = pF_pre.copy()
            pL_over[2] = max(pL_pre[2] + 0.22, stand_h + 0.56)
            pF_over[2] = max(pF_pre[2] + 0.22, stand_h + 0.56)
        else:
            pL_pre = pL + np.array([0.0, 0.0, 0.18])
            pF_pre = pF + np.array([0.0, 0.0, 0.18])
            pL_over, pF_over = pL_pre.copy(), pF_pre.copy()

        ctx.update({
            'plan': plan,
            'bumper_z0': float(bp_gt[2]),
            'pL_grasp': pL,
            'pF_grasp': pF,
            'RL_grasp': RL,
            'RF_grasp': RF,
            'pL_pre': pL_pre,
            'pF_pre': pF_pre,
            'pL_over': pL_over,
            'pF_over': pF_over,
            'v_front_ax': v_front,
        })
        self.diag['plan'] = {
            'reason': plan.reason,
            'pL_uvw': self._in_plan_frame(ctx, pL), 'pF_uvw': self._in_plan_frame(ctx, pF),
            'thickness_mm': [round(plan.thickness_leader_m * 1000, 1), round(plan.thickness_follower_m * 1000, 1)],
            'span_m': round(plan.span_m, 4),
            'bumper_gt_xyz': [round(float(x), 4) for x in bp_gt],
            'frame_origin': [round(float(x), 4) for x in plan.frame_origin_world],
            'shoulder_L': [round(float(x), 4) for x in sh_L], 'shoulder_F': [round(float(x), 4) for x in sh_F],
        }
        print(
            f'[coop_runner] 파지 계획 완료 ({plan.reason}): span={plan.span_m:.3f}m, '
            f'thick=({plan.thickness_leader_m*1000:.1f},{plan.thickness_follower_m*1000:.1f})mm',
            flush=True,
        )

    def _teleport_base(self, robot, goal_xy: np.ndarray, goal_yaw: float):
        """(시험 전용) 로봇 베이스를 목표 xy·yaw 로 순간 이동하고 속도를 0 으로 만든다. base_link 기준으로 목표를 맞춘다."""
        pos, ori = robot.art.get_world_poses()
        pos = np.asarray(pos.numpy() if hasattr(pos, 'numpy') else pos, float).reshape(-1, 3)[0]
        ori = np.asarray(ori.numpy() if hasattr(ori, 'numpy') else ori, float).reshape(-1, 4)[0]   # wxyz
        b_xy, b_yaw = robot.base_xy_yaw()
        dth = goal_yaw - b_yaw
        c, sn = math.cos(dth), math.sin(dth)
        off = pos[:2] - b_xy                                   # 루트 - base_link 오프셋 (베이스 둘레로 회전)
        new_xy = goal_xy + np.array([c * off[0] - sn * off[1], sn * off[0] + c * off[1]])
        yaw_root = _yaw_from_quat(ori) + dth
        new_pos = np.array([[new_xy[0], new_xy[1], pos[2]]])
        new_ori = np.array([[math.cos(yaw_root / 2.0), 0.0, 0.0, math.sin(yaw_root / 2.0)]])
        robot.art.set_world_poses(positions=new_pos, orientations=new_ori)
        n_dof = len(list(robot.art.dof_names))
        robot.art.set_dof_velocities(np.zeros((1, n_dof)))
        robot.stop_wheels()

    def _enter_pregrasp(self, ctx: dict, sim_now: float):
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']
        qLp, okLp = L.solve_ik_tcp(ctx['pL_pre'], ctx['RL_grasp'], warm_start=L.get_arm_q())
        qFp, okFp = F.solve_ik_tcp(ctx['pF_pre'], ctx['RF_grasp'], warm_start=F.get_arm_q())
        if not (okLp and okFp):
            raise RuntimeError(f'범퍼 pregrasp IK 실패 (L={okLp}, F={okFp})')
        ctx['qL_pre'] = qLp
        ctx['qF_pre'] = qFp
        ctx['stage_name'] = 'pregrasp'
        ctx['sim_t0'] = sim_now

    _GT_TRACK_STAGES = ('gather_drive', 'survey_move', 'survey_capture', 'observe_move', 'observe_capture',
                        'high_transit', 'over_bumper', 'pregrasp')

    def _gt_bumper_track(self, ctx: dict, st: str):
        """평가 전용: 인식~파지 전 구간에서 범퍼 GT 자세가 흔들렸는지 단계별 최대 변위·기울기를 기록 (계획엔 미사용)."""
        if st not in self._GT_TRACK_STAGES:
            return
        # 물리 텐서 뷰를 새로 만들면 주행 중 로봇 뷰가 무효화되므로 USD 행렬(렌더 주기 갱신)로만 읽는다
        try:
            from pxr import Usd, UsdGeom
            import omni.usd
            prim = omni.usd.get_context().get_stage().GetPrimAtPath(ctx['bpath'])
            M = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()), dtype=float)
        except Exception:
            return
        p = M[3, :3].copy()
        zax = M[2, :3] / max(1e-9, float(np.linalg.norm(M[2, :3])))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(zax[2])))))
        tr = self.diag.setdefault('gt_bumper_track', {})
        if 'ref' not in tr:
            tr['ref'] = {'stage': st, 'p': [round(float(v), 4) for v in p], 'tilt_deg': round(tilt, 3)}
        ref = np.array(tr['ref']['p'])
        d = float(np.linalg.norm(p - ref)) * 1000.0
        e = tr.setdefault(st, {'max_disp_mm': 0.0, 'max_tilt_deg': 0.0})
        if d >= e['max_disp_mm']:
            e['max_disp_mm'] = round(d, 1)
            e['disp_xyz_mm'] = [round(float(v) * 1000, 1) for v in (p - ref)]
            e['at_sim_t'] = round(float(self.world.current_time), 2)
        e['max_tilt_deg'] = round(max(e['max_tilt_deg'], tilt), 3)
        e['end_p'] = [round(float(v), 4) for v in p]
        e['end_tilt_deg'] = round(tilt, 3)
        # 시계열(약 20 Hz): 범퍼 변위 · 두 로봇 몸통 변위 · 팔 관절 속도 → 누가 언제 범퍼를 흔드는지 대조
        if self._tick % self._ticks(1.0 / 20.0) == 0:
            try:
                bl, _ = ctx['L'].base_xy_yaw()
                bf, _ = ctx['F'].base_xy_yaw()
                rows = tr.setdefault('_series', [])
                if 'base_ref' not in tr:
                    tr['base_ref'] = {'L': [float(v) for v in bl], 'F': [float(v) for v in bf]}
                dl = (np.asarray(bl) - np.array(tr['base_ref']['L'])) * 1000.0
                df = (np.asarray(bf) - np.array(tr['base_ref']['F'])) * 1000.0
                dp = (p - ref) * 1000.0
                rows.append([round(float(self.world.current_time), 2), st, round(float(dp[0]), 1), round(float(dp[1]), 1),
                             round(float(dp[2]), 1), round(tilt, 3),
                             round(float(dl[0]), 1), round(float(dl[1]), 1), round(float(df[0]), 1), round(float(df[1]), 1),
                             [round(float(v), 3) for v in ctx['L'].pose('tcp')[0]], [round(float(v), 3) for v in ctx['F'].pose('tcp')[0]],
                             [round(float(v), 3) for v in p]])
            except Exception:
                pass

    def _step_active(self, ctx: dict, dt: float):
        cid = ctx['cid']
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']
        st = ctx['stage_name']
        sim_now = float(self.world.current_time)
        _sc = self.free_scale if st in ('stopping', 'gather_drive', 'survey_move', 'observe_move', 'high_transit', 'over_bumper',
                                        'pregrasp', 'retreating', 'returning') else 1.0
        if st == 'pregrasp' and os.environ.get('COOP_SKIP_TRANSIT', '1') == '1':
            _sc = 1.0
        L.arm_scale = F.arm_scale = _sc
        self._gt_bumper_track(ctx, st)

        if st == 'stopping':
            L.stop_wheels()
            F.stop_wheels()
            L.hold_current_arm()
            F.hold_current_arm()
            l_stopped = float(np.max(np.abs(L.get_wheel_vel()))) < 0.15
            f_stopped = float(np.max(np.abs(F.get_wheel_vel()))) < 0.15
            if int(sim_now * 20) != ctx.get('_last_stop_pub', -1):
                ctx['_last_stop_pub'] = int(sim_now * 20)
                self._emit_phase(cid, PHASE_STOPPING, l_stopped, f_stopped)
            if (l_stopped and f_stopped) or (time.monotonic() - ctx['t_stage'] > 2.5):
                at_pickup = ctx['at_pickup']
                self._cleanup_active(ctx)
                self._emit_done(cid, False, True, True, False, at_pickup, '취소/정지 요청 · 양쪽 정지 확인')
            return

        if st == 'gather_drive' and ctx.get('_fast_wait', 0) > 0:
            ctx['_fast_wait'] -= 1
            L.stop_wheels()
            F.stop_wheels()
            L.set_arm_q_smooth(_TRAVEL_Q, 1.6, dt)
            F.set_arm_q_smooth(_TRAVEL_Q, 1.6, dt)
            return

        if st == 'gather_drive':
            L.set_arm_q_smooth(_TRAVEL_Q, 1.6, dt)
            F.set_arm_q_smooth(_TRAVEL_Q, 1.6, dt)
            L.set_finger_target(L.finger_open_rad)
            F.set_finger_target(F.finger_open_rad)
            xy_L, yaw_L = L.base_xy_yaw()
            xy_F, yaw_F = F.base_xy_yaw()
            w_L, ok_L, _, _ = ctx['drv_L'].compute(xy_L, yaw_L)
            w_F, ok_F, _, _ = ctx['drv_F'].compute(xy_F, yaw_F)
            L.set_wheel_rates(w_L)
            F.set_wheel_rates(w_F)
            if ok_L and ok_F:
                ctx['wp_idx'] += 1
                if ctx['wp_idx'] < len(ctx['gather_wps']):
                    is_last = ctx['wp_idx'] == len(ctx['gather_wps']) - 1
                    gL, gF = ctx['gather_wps'][ctx['wp_idx']]
                    tol = 0.018 if is_last else 0.10
                    yaw_tol = math.radians(1.5) if is_last else math.radians(3.0)
                    spd = 0.40 if is_last else self.free_gather_v
                    ctx['drv_L'] = MecanumFormationDriver(gL[:2], gL[2], v_max=spd, w_max=0.85, pos_tol_m=tol, yaw_tol_rad=yaw_tol)
                    ctx['drv_F'] = MecanumFormationDriver(gF[:2], gF[2], v_max=spd, w_max=0.85, pos_tol_m=tol, yaw_tol_rad=yaw_tol)
                else:
                    L.stop_wheels()
                    F.stop_wheels()
                    if self._marker_mode() and self.bumper_detect == 'seg':
                        self._start_survey(ctx, sim_now)
                    elif self._marker_mode():
                        self._start_observe(ctx, sim_now)
                    else:
                        self._plan_wing_grasp(ctx)
                        ctx['stage_name'] = 'high_transit'
                        ctx['sim_t0'] = sim_now
            return

        if st == 'survey_move':
            L.stop_wheels()
            F.stop_wheels()
            dL = L.set_arm_q_smooth(ctx['survey']['q'], 1.6, dt)
            F.set_arm_q_smooth(_TRAVEL_Q, 1.0, dt)
            if dL or (sim_now - ctx['sim_t0'] > 6.0):
                ctx['stage_name'] = 'survey_capture'
                ctx['sim_t0'] = sim_now
            return

        if st == 'survey_capture':
            L.stop_wheels()
            F.stop_wheels()
            L.set_arm_q_smooth(ctx['survey']['q'], 1.0, dt)
            F.set_arm_q_smooth(_TRAVEL_Q, 1.0, dt)
            prior = self._survey_step(ctx)
            if prior is not None:
                self._start_observe(ctx, sim_now, prior=prior)
            return

        if st == 'observe_move':
            L.stop_wheels()
            F.stop_wheels()
            ph = ctx.get('obs_phase', 0)
            tL = ctx['obs']['L'].get('q_hi') if ph == 0 else None
            tF = ctx['obs']['F'].get('q_hi') if ph == 0 else None
            # 위 경유점까지는 빠르게, 마지막 하강은 천천히 (빠르면 관절 응답이 목표를 지나쳐 손이 범퍼 높이까지 내려와 침)
            _spd = 1.6 if (ph == 0 and tL is not None) else self.observe_descent_speed
            if _spd < 1.6:
                L.arm_scale = F.arm_scale = 1.0
            dL = L.set_arm_q_smooth(ctx['obs']['L']['q'] if tL is None else tL, _spd, dt)
            dF = F.set_arm_q_smooth(ctx['obs']['F']['q'] if tF is None else tF, _spd, dt)
            if ph == 0 and ((dL and dF) or (sim_now - ctx['sim_t0'] > 6.0)):
                ctx['obs_phase'] = 1
                ctx['sim_t0'] = sim_now
                return
            if ph == 1 and ((dL and dF) or (sim_now - ctx['sim_t0'] > 6.0)):
                ctx['stage_name'] = 'observe_capture'
                ctx['obs_tick'] = self._tick
                ctx['obs_try'] = 0
                ctx['sim_t0'] = sim_now
            return

        if st == 'observe_capture':
            L.stop_wheels()
            F.stop_wheels()
            L.set_arm_q_smooth(ctx['obs']['L']['q'], 1.0, dt)
            F.set_arm_q_smooth(ctx['obs']['F']['q'], 1.0, dt)
            if self._observe_capture(ctx):
                self._plan_wing_grasp(ctx)
                if os.environ.get('COOP_SKIP_TRANSIT', '1') == '1':
                    # 마커 방식: 팔이 이미 범퍼 위(관측 자세)에 있어 옛 경유 자세(high_transit/over_bumper)로 갈 필요가 없다.
                    # 현재 관절을 시드로 푼 pregrasp 로 바로 간다 (J6 도 한 번만 회전).
                    self._enter_pregrasp(ctx, sim_now)
                else:
                    ctx['stage_name'] = 'high_transit'
                    ctx['sim_t0'] = sim_now
            return

        if st == 'high_transit':
            L.stop_wheels()
            F.stop_wheels()
            dL = L.set_arm_q_smooth(_HIGH_OUT_L, 1.6, dt)
            dF = F.set_arm_q_smooth(_HIGH_OUT_F, 1.6, dt)
            if (dL and dF) or (sim_now - ctx['sim_t0'] > 3.8):
                qLo, okLo = L.solve_ik_tcp(ctx['pL_over'], ctx['RL_grasp'], warm_start=_HIGH_OUT_L)
                qFo, okFo = F.solve_ik_tcp(ctx['pF_over'], ctx['RF_grasp'], warm_start=_HIGH_OUT_F)
                if okLo and okFo:
                    ctx['qL_over'] = qLo
                    ctx['qF_over'] = qFo
                    ctx['stage_name'] = 'over_bumper'
                    ctx['sim_t0'] = sim_now
                else:
                    self._enter_pregrasp(ctx, sim_now)
            return

        if st == 'over_bumper':
            L.stop_wheels()
            F.stop_wheels()
            dL = L.set_arm_q_smooth(ctx['qL_over'], 1.4, dt)
            dF = F.set_arm_q_smooth(ctx['qF_over'], 1.4, dt)
            if (dL and dF) or (sim_now - ctx['sim_t0'] > 3.8):
                self._enter_pregrasp(ctx, sim_now)
            return

        if st == 'pregrasp':
            L.stop_wheels()
            F.stop_wheels()
            _pre_spd = self.observe_descent_speed if os.environ.get('COOP_SKIP_TRANSIT', '1') == '1' else 1.3
            dL = L.set_arm_q_smooth(ctx['qL_pre'], _pre_spd, dt)
            dF = F.set_arm_q_smooth(ctx['qF_pre'], _pre_spd, dt)
            if (dL and dF) or (sim_now - ctx['sim_t0'] > 4.0):
                ctx['qL_hold'] = L.get_arm_q()
                ctx['qF_hold'] = F.get_arm_q()
                ctx['stage_name'] = 'leader_slide'
                ctx['sim_t0'] = sim_now
            return

        if st == 'leader_slide':
            # 양팔 동시 수직 하강 (1.20m 이격된 양쪽 손잡이로 불필요한 순차 대기 없이 동시에 진입)
            L.stop_wheels()
            F.stop_wheels()
            s = min_jerk(min(1.0, (sim_now - ctx['sim_t0']) / 1.4))
            pL_cur = (1.0 - s) * ctx['pL_pre'] + s * ctx['pL_grasp']
            pF_cur = (1.0 - s) * ctx['pF_pre'] + s * ctx['pF_grasp']
            qL, okL = self._ik(ctx, 'L', L, pL_cur, ctx['RL_grasp'])
            qF, okF = self._ik(ctx, 'F', F, pF_cur, ctx['RF_grasp'])
            if okL:
                ctx['qL_hold'] = qL
            if okF:
                ctx['qF_hold'] = qF
            L.set_arm_q_smooth(ctx['qL_hold'], 1.15, dt)
            F.set_arm_q_smooth(ctx['qF_hold'], 1.15, dt)
            if sim_now - ctx['sim_t0'] >= 1.65:
                pLm, _ = L.tcp_pose_world()
                pFm, _ = F.tcp_pose_world()
                err_L = float(np.linalg.norm(pLm - ctx['pL_grasp']))
                err_F = float(np.linalg.norm(pFm - ctx['pF_grasp']))
                self.diag['slide_end'] = {
                    'err_L_mm': round(err_L * 1000, 1), 'err_F_mm': round(err_F * 1000, 1),
                    'tcpL_uvw': self._in_plan_frame(ctx, pLm), 'tcpF_uvw': self._in_plan_frame(ctx, pFm),
                }
                print(f'[coop_runner] 날개 진입 오차 L={err_L*1000:.1f}mm F={err_F*1000:.1f}mm '
                      f'tcpL_uvw={self.diag["slide_end"]["tcpL_uvw"]} tcpF_uvw={self.diag["slide_end"]["tcpF_uvw"]}',
                      flush=True)
                if err_L > 0.055 or err_F > 0.055:
                    raise RuntimeError(
                        f'범퍼 날개 진입 위치 오차 초과 (L={err_L*1000:.1f}mm, F={err_F*1000:.1f}mm)'
                    )
                ctx['stage_name'] = 'grasp_close'
                ctx['sim_t0'] = sim_now
            return

        if st == 'follower_slide':
            L.stop_wheels()
            F.stop_wheels()
            s = min_jerk(min(1.0, (sim_now - ctx['sim_t0']) / 1.4))
            p_cur = (1.0 - s) * ctx['pF_pre'] + s * ctx['pF_grasp']
            qF, ok = self._ik(ctx, 'F', F, p_cur, ctx['RF_grasp'])
            if ok:
                ctx['qF_hold'] = qF
            L.set_arm_q_smooth(ctx['qL_hold'], 0.9, dt)
            F.set_arm_q_smooth(ctx['qF_hold'], 1.15, dt)
            if sim_now - ctx['sim_t0'] >= 1.55:
                pLm, _ = L.tcp_pose_world()
                pFm, _ = F.tcp_pose_world()
                err_L = float(np.linalg.norm(pLm - ctx['pL_grasp']))
                err_F = float(np.linalg.norm(pFm - ctx['pF_grasp']))
                self.diag['slide_end'] = {
                    'err_L_mm': round(err_L * 1000, 1), 'err_F_mm': round(err_F * 1000, 1),
                    'tcpL_uvw': self._in_plan_frame(ctx, pLm), 'tcpF_uvw': self._in_plan_frame(ctx, pFm),
                }
                print(f'[coop_runner] 날개 진입 오차 L={err_L*1000:.1f}mm F={err_F*1000:.1f}mm '
                      f'tcpL_uvw={self.diag["slide_end"]["tcpL_uvw"]} tcpF_uvw={self.diag["slide_end"]["tcpF_uvw"]}',
                      flush=True)
                if err_L > 0.055 or err_F > 0.055:
                    raise RuntimeError(
                        f'범퍼 날개 진입 위치 오차 초과 (L={err_L*1000:.1f}mm, F={err_F*1000:.1f}mm)'
                    )
                ctx['stage_name'] = 'grasp_close'
                ctx['sim_t0'] = sim_now
            return

        if st == 'grasp_close':
            # PR #36 정적 탄성 예압: 탐색 닫힘 0.620 rad(빈손 자기충돌 0) -> 정지각 측정 후 0.638 rad(<0.648) 이내 +0.032 rad 예압 잠금
            L.stop_wheels()
            F.stop_wheels()
            dt_c = sim_now - ctx['sim_t0']
            pad_cap = str((((self.cfg.get('unified_env') or {}).get('robot_hardware') or {}).get('pad_cap', 'taper')))
            if pad_cap == 'flat':
                # 2mm 평면 패드(빈손 자기접촉 ≈0.680 rad): 35mm 손잡이 목 정지각(≈0.620 rad)에서 과압착(수박씨 이탈) 없이 탄성 예압 확보
                search_cap = min(L.finger_close_rad - 0.070, 0.625)
                hold_cap = min(L.finger_close_rad - 0.050, 0.648)
            else:
                search_cap = min(L.finger_close_rad - 0.080, 0.620)
                hold_cap = min(L.finger_close_rad - 0.065, 0.630)
            L.set_arm_q_smooth(ctx['qL_hold'], 0.85, dt)
            F.set_arm_q_smooth(ctx['qF_hold'], 0.85, dt)
            if dt_c < 1.35:
                frac_L = min(1.0, dt_c / 0.80)
                frac_F = min(1.0, max(0.0, (dt_c - 0.15)) / 0.80)
                L.set_finger_target(L.finger_open_rad + frac_L * (search_cap - L.finger_open_rad))
                F.set_finger_target(F.finger_open_rad + frac_F * (search_cap - F.finger_open_rad))
            elif not ctx.get('preload_locked', False):
                l_stall = L.get_finger_rad()
                f_stall = F.get_finger_rad()
                rL = min(hold_cap, l_stall + self.preload_rad)
                rF = min(hold_cap, f_stall + self.preload_rad)
                L.set_finger_target(rL)
                F.set_finger_target(rF)
                ctx['preload_locked'] = True
                self.diag['stall'] = {'L': self._pad_diag(ctx, L), 'F': self._pad_diag(ctx, F),
                                      'finger_close_limit_rad': round(L.finger_close_rad, 4)}
                print(f'[coop_runner] 정지 시 패드: {self.diag["stall"]}', flush=True)
                self._write_diag()
                print(
                    f'[coop_runner] 정지각 예압 잠금: L_stall={l_stall:.4f}->{rL:.4f} rad, '
                    f'F_stall={f_stall:.4f}->{rF:.4f} rad',
                    flush=True,
                )
            elif dt_c >= 1.55:
                pLm, RLm = L.tcp_pose_world()
                pFm, RFm = F.tcp_pose_world()
                coord = LeaderFollowerCoordinator(
                    AdmittanceConfig(enabled=True, kp_xy=0.35, lpf_alpha=float(1.0 - (1.0 - 0.12) ** (120.0 / max(1.0, self.physics_hz / self.ik_div))), max_comp_xy_m=0.015, stiff_z=True)
                )
                coord.lock_grasp_relation(pLm, RLm, pFm, RFm)
                ctx['coord'] = coord
                ctx['stage_name'] = 'coop_lift'
                self._snap_views(ctx, '1_grip_closed', 'grip')
                ctx['sim_t0'] = sim_now
            return

        if st == 'coop_lift':
            L.stop_wheels()
            F.stop_wheels()
            s = min(1.0, (sim_now - ctx['sim_t0']) / 2.2)
            p_des, R_des = ctx['coord'].leader_lift_target(s, 0.18)
            qL, okL = self._ik(ctx, 'L', L, p_des, R_des)
            if okL:
                L.set_arm_q_smooth(qL, 1.15, dt)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].follower_target_from_leader(pLm, RLm, pFm)
            qF, okF = self._ik(ctx, 'F', F, pF_des, RF_des)
            if okF:
                F.set_arm_q_smooth(qF, 1.25, dt)
            if sim_now - ctx['sim_t0'] >= 2.5:
                bp_now, _ = self._bumper_pose(ctx)
                dz_b = float(bp_now[2]) - float(ctx.get('bumper_z0', 0.45)) if bp_now is not None else 0.0
                ctx['bumper_z_top'] = float(bp_now[2]) if bp_now is not None else None
                _bp0, _bq0 = self._bumper_pose(ctx)
                ctx['level_Rb0'] = _quat_to_rotm(_bq0) if _bq0 is not None else None
                ctx['level_corr'] = 0.0
                if dz_b < 0.06:
                    raise RuntimeError(f'범퍼 부양 미확인 (dz={dz_b*1000:.1f}mm < 60mm)')
                if self.stop_after_lift and 'lift_end' not in self.diag:
                    bpz, bqz = self._bumper_pose(ctx)
                    Rb = _quat_to_rotm(bqz)
                    self.diag['lift_end'] = {
                        'dz_mm': round(dz_b * 1000, 1),
                        'pitch_deg': round(math.degrees(math.asin(max(-1.0, min(1.0, -Rb[2, 0])))), 3),
                        'roll_deg': round(math.degrees(math.atan2(Rb[2, 1], Rb[2, 2])), 3),
                        'L': self._pad_diag(ctx, L), 'F': self._pad_diag(ctx, F),
                    }
                if self.stop_after_lift:
                    ctx.setdefault('hold_t0', sim_now)
                    if sim_now - ctx['hold_t0'] < 6.0:
                        # 들어 올린 상태로 6초 정지 유지 (피치 변화 관찰) 후 종료
                        self._trace(ctx, L, F, sim_now)
                        return
                    bpz, bqz = self._bumper_pose(ctx)
                    Rb = _quat_to_rotm(bqz)
                    self.diag['hold_end_pitch_deg'] = round(math.degrees(math.asin(max(-1.0, min(1.0, -Rb[2, 0])))), 3)
                    self._write_diag()
                    raise RuntimeError(f'진단 모드: 들기 후 중단 (dz={dz_b*1000:.1f}mm)')
                if 'ft_locked' not in ctx:
                    bL_xy, yaw_L = L.base_xy_yaw()
                    bF_xy, yaw_F = F.base_xy_yaw()
                    ft = FormationTransportController(kp_xy=1.65, kp_rel=0.88, kp_yaw=2.1, v_max=0.45, w_max=0.34)
                    plan = ctx['plan']
                    ft.lock_formation(
                        bL_xy, yaw_L, bF_xy, yaw_F, p_des, R_des,
                        est_bumper_xy=np.asarray(plan.frame_origin_world[:2], float),
                        est_bumper_v_axis=np.asarray(plan.front_axis_world[:2], float),
                    )
                    ctx['ft_locked'] = ft
                ft = ctx['ft_locked']
                rx, ry = float(ctx['recv_st']['xy'][0]), float(ctx['recv_st']['xy'][1])
                ryaw = math.radians(float(ctx['recv_st'].get('station_yaw_deg', 90.0)))
                ctx['at_pickup'] = False
                cx, cy = self._corridor_xy()
                if self.corner_turn:
                    # 메카넘 옆걸음(롤러 미끄러짐으로 추종 지연·범퍼 숙임)을 피하려고 모서리에서 대형을 제자리 90° 회전,
                    # 긴 복도(+x)는 두 로봇이 앞으로 주행하게 한다. 회전 반경 ≈ 스팬/2 ≈ 1.25m (지도상 여유 ≥ 3.9m).
                    corridor_wps = [
                        (cx, cy, math.pi / 2.0),
                        (cx, cy, 0.0),
                        (rx, cy, 0.0),
                        (rx, cy, ryaw),
                    ]
                else:
                    corridor_wps = [
                        (cx, cy, math.pi / 2.0),
                        (rx, cy, ryaw),
                    ]
                self.diag.setdefault('route', {})['waypoints'] = [[round(a, 3), round(b, 3), round(math.degrees(c), 1)]
                                                                  for a, b, c in corridor_wps]
                self._write_diag()
                segs = ft.plan_waypoints_to_place(
                    np.array([rx, ry], float), ryaw,
                    retreat_m=0.95, v_cruise=self.carry_v, w_cruise=self.carry_w,
                    corridor_waypoints=corridor_wps,
                )
                if self.profile == 'ramp':
                    segs = self._retime_segments(segs, ft.base_span0)
                print('[coop_runner] 운반 구간: ' + ', '.join(
                    f"{sg['name']}({sg['duration_s']:.1f}s)" for sg in segs), flush=True)
                ctx['ft'] = ft
                ctx['segments'] = segs
                ctx['snap_seg'] = int(np.argmax([float(np.linalg.norm(np.asarray(sg['c_end']) - np.asarray(sg['c_start'])))
                                                 for sg in segs]))
                ctx['seg_idx'] = 0
                ctx['sim_t0'] = sim_now
                ctx['stage_name'] = 'transport'
                self._emit_phase(cid, PHASE_TRANSPORTING)
            return

        if st == 'transport':
            seg = ctx['segments'][ctx['seg_idx']]
            dur = float(seg['duration_s'])
            tau = min(1.0, (sim_now - ctx['sim_t0']) / max(dur, 0.1))
            if ctx['seg_idx'] == 0 and tau > 0.6:
                self._snap_views(ctx, '2_lifted_retreat', 'wide')
            elif ctx['seg_idx'] == ctx.get('snap_seg', 3) and tau > 0.5:
                self._snap_views(ctx, '3_transport_forward', 'wide')
            bL_xy, yaw_L = L.base_xy_yaw()
            bF_xy, yaw_F = F.base_xy_yaw()
            wL, wF, pL_des, RL_des, fdiag = ctx['ft'].step_segment(
                tau, dur, seg['c_start'], seg['dtheta_start'], seg['c_end'], seg['dtheta_end'],
                bL_xy, yaw_L, bF_xy, yaw_F,
                ramp_s=(self.ramp_s if self.profile == 'ramp' else None),
            )
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, cdiag = ctx['coord'].follower_target_from_leader(
                pLm, RLm, pFm, dtheta_override=fdiag['form_dtheta_rad'],
            )
            self._check_drop(ctx)
            RL_des, RF_des = self._level(ctx, L, F, RL_des, RF_des, dt, update=True)
            lag_pos = self.track_gov_mm > 0.0 and fdiag['form_track_err_mm'] > self.track_gov_mm
            lag_yaw = self.track_gov_deg > 0.0 and abs(fdiag.get('form_yaw_err_deg', 0.0)) > self.track_gov_deg
            if lag_pos or lag_yaw:
                # 메카넘 옆걸음 미끄러짐 등으로 실제 대형이 뒤처지면 기준 시간을 늦춰 기다린다
                ctx['sim_t0'] += dt
                ctx['gov_s'] = ctx.get('gov_s', 0.0) + dt
            self._trace(ctx, L, F, sim_now, {
                'span_err_mm': round(cdiag['span_err_mm'], 2), 'kin_err_mm': round(cdiag['kin_err_mm'], 2),
                'form_track_err_mm': round(fdiag['form_track_err_mm'], 2),
                'base_span_err_mm': round(fdiag['base_span_err_mm'], 2),
                'form_yaw_err_deg': round(fdiag.get('form_yaw_err_deg', 0.0), 3),
                'level_err_deg': round(ctx.get('level_err_deg', 0.0), 3),
                'level_corr_deg': round(math.degrees(ctx.get('level_corr', 0.0)), 3),
            })
            qL, okL = self._ik(ctx, 'L', L, pL_des, RL_des)
            qF, okF = self._ik(ctx, 'F', F, pF_des, RF_des)
            if okL:
                L.set_arm_q_smooth(qL, 2.2, dt)
            if okF:
                F.set_arm_q_smooth(qF, 2.2, dt)
            if tau >= 1.0:
                if ctx.get('gov_s', 0.0) > 0.0:
                    print(f"[coop_runner] 구간 {ctx['seg_idx']} 추종 대기 {ctx['gov_s']:.1f}s", flush=True)
                    ctx['gov_s'] = 0.0
                ctx['seg_idx'] += 1
                ctx['sim_t0'] = sim_now
                if ctx['seg_idx'] >= len(ctx['segments']):
                    ctx['stage_name'] = 'dock_settle'
            return

        if st == 'dock_settle':
            self._check_drop(ctx)
            last_seg = ctx['segments'][-1]
            bL_xy, yaw_L = L.base_xy_yaw()
            bF_xy, yaw_F = F.base_xy_yaw()
            wL, wF, pL_des, RL_des, fdiag = ctx['ft'].step_segment(
                1.0, 1.0, last_seg['c_end'], last_seg['dtheta_end'], last_seg['c_end'], last_seg['dtheta_end'],
                bL_xy, yaw_L, bF_xy, yaw_F,
            )
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].follower_target_from_leader(
                pLm, RLm, pFm, dtheta_override=fdiag['form_dtheta_rad'],
            )
            RL_des, RF_des = self._level(ctx, L, F, RL_des, RF_des, dt, update=True)
            qL, okL = self._ik(ctx, 'L', L, pL_des, RL_des)
            qF, okF = self._ik(ctx, 'F', F, pF_des, RF_des)
            if okL:
                L.set_arm_q_smooth(qL, 1.6, dt)
            if okF:
                F.set_arm_q_smooth(qF, 1.6, dt)
            if sim_now - ctx['sim_t0'] >= 0.9:
                L.stop_wheels()
                F.stop_wheels()
                ctx['bL_dock_xy'], _ = L.base_xy_yaw()
                ctx['bF_dock_xy'], _ = F.base_xy_yaw()
                ctx['sim_t0'] = sim_now
                ctx['stage_name'] = 'seating'
                self._emit_phase(cid, PHASE_SEATING)
            return

        if st == 'seating':
            L.stop_wheels()
            F.stop_wheels()
            dt_s = sim_now - ctx['sim_t0']
            # 고정 18cm 를 끝까지 누르면, 숙인 범퍼의 한쪽 모서리가 먼저 닿은 뒤 지렛대처럼 들려 뒤집힌다(T2).
            # 거치대 접촉(범퍼가 손보다 덜 내려감 또는 안착 높이 도달)을 감지하면 그 자리에서 멈추고 놓는다.
            bp_s, _ = self._bumper_pose(ctx)
            if 'seat' not in ctx:
                z_ref = (float(ctx.get('bumper_z0', bp_s[2])) - float(ctx['pickup_st'].get('top_z', 0.25))
                         + float(ctx['recv_st'].get('top_z', 0.25)))
                ctx['seat'] = {'z0': float(bp_s[2]), 'z_ref': z_ref, 'tcp_z0': float(L.tcp_pose_world()[0][2]),
                               'dz_need': max(0.0, float(bp_s[2]) - z_ref + 0.01), 's': 0.0, 't_contact': None}
            seat = ctx['seat']
            if seat['t_contact'] is None:
                seat['s'] = min_jerk(min(1.0, dt_s / 2.6))
                # 팔 추종 지연에 속지 않도록 명령값이 아니라 실제 손(TCP) 하강량과 범퍼 하강량을 비교한다
                d_tcp = seat['tcp_z0'] - float(L.tcp_pose_world()[0][2])
                d_bmp = seat['z0'] - float(bp_s[2])
                z_exp = seat['z0'] - d_tcp
                if (d_tcp - d_bmp > 0.012) or (float(bp_s[2]) < seat['z_ref'] + 0.012) or seat['s'] >= 1.0:
                    seat['t_contact'] = sim_now
                    self.diag['seat_contact'] = {'t_rel_s': round(dt_s, 3), 'bumper_z': round(float(bp_s[2]), 4),
                                                 'z_exp': round(z_exp, 4), 'z_ref': round(seat['z_ref'], 4)}
                    print(f"[coop_runner] 거치대 접촉 감지: {dt_s:.2f}s bumper_z={bp_s[2]:.3f} 기대={z_exp:.3f}", flush=True)
            p_des, R_des, dtheta_low = ctx['ft'].leader_target_from_measured_bases(
                ctx['bL_dock_xy'], ctx['bF_dock_xy'], obj_dz=-seat['dz_need'] * seat['s'],
            )
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].follower_target_from_leader(
                pLm, RLm, pFm, dtheta_override=dtheta_low,
            )
            R_des, RF_des = self._level(ctx, L, F, R_des, RF_des, dt, update=False)
            qL, okL = self._ik(ctx, 'L', L, p_des, R_des)
            if okL:
                L.set_arm_q_smooth(qL, 1.3, dt)
            qF, okF = self._ik(ctx, 'F', F, pF_des, RF_des)
            if okF:
                F.set_arm_q_smooth(qF, 1.3, dt)
            t_c = seat['t_contact']
            if t_c is not None and sim_now - t_c >= 0.25:
                L.set_finger_target(L.finger_open_rad)
                F.set_finger_target(F.finger_open_rad)
            if t_c is not None and sim_now - t_c >= 1.05:
                # 손가락은 범퍼 바깥(+앞축)에서 안쪽으로 밀어 넣어 잡았으므로, 몸통을 빼기 전에
                # 반대 방향(+앞축)으로 손가락을 빼고 위로 올린다 (안 하면 벌린 손가락이 날개를 걸어 범퍼를 끌고 감)
                ryaw = math.radians(float(ctx['recv_st'].get('station_yaw_deg', 90.0)))
                pyaw = math.radians(float(ctx['pickup_st'].get('station_yaw_deg', 90.0)))
                vf = np.asarray(ctx['v_front_ax'], float)
                c, s_ = math.cos(ryaw - pyaw), math.sin(ryaw - pyaw)
                v_out = np.array([c * vf[0] - s_ * vf[1], s_ * vf[0] + c * vf[1], 0.0], float)
                v_out /= max(np.linalg.norm(v_out), 1e-9)
                top_z = float(ctx['recv_st'].get('top_z', 0.25))
                rel = {}
                if ctx.get('grasp_mode') == 'handle':
                    v_out = np.array([0.0, 0.0, 1.0])     # 손잡이는 위에서 집었으므로 위로 뺀다
                for key, rb in (('L', L), ('F', F)):
                    p0, R0 = rb.tcp_pose_world()
                    p1 = np.asarray(p0, float) + self.release_out_m * v_out
                    p2 = p1.copy()
                    p2[2] = max(p1[2] + 0.22, top_z + 0.56)
                    rel[key] = (np.asarray(p0, float), p1, p2, np.asarray(R0, float))
                ctx['release'] = rel
                ctx['stage_name'] = 'release_out'
                self._snap_views(ctx, '4_seated_release', 'wide')
                ctx['sim_t0'] = sim_now
            return

        if st == 'release_out':
            L.stop_wheels()
            F.stop_wheels()
            dt_o = sim_now - ctx['sim_t0']
            # 접근의 역순: 손가락 앞축 바깥으로 빼기(pre) → 위로(over) → 높은 대기 자세(HIGH_OUT), 몸통은 정지
            done_hi = True
            for key, rb, q_hi in (('L', L, _HIGH_OUT_L), ('F', F, _HIGH_OUT_F)):
                p0, p1, p2, R0 = ctx['release'][key]
                if dt_o < 2.7:
                    if dt_o < 1.3:
                        s = min_jerk(min(1.0, dt_o / 1.2))
                        pt = (1.0 - s) * p0 + s * p1
                    else:
                        s = min_jerk(min(1.0, (dt_o - 1.3) / 1.2))
                        pt = (1.0 - s) * p1 + s * p2
                    q, ok = self._ik(ctx, key, rb, pt, R0)
                    if ok:
                        rb.set_arm_q_smooth(q, 1.6, dt)
                    else:
                        ctx.setdefault('release_ik_fail', {}).setdefault(key, 0)
                        ctx['release_ik_fail'][key] += 1
                    done_hi = False
                else:
                    if 'release_meas' not in ctx:
                        ctx['release_meas'] = {}
                    if key not in ctx['release_meas']:
                        pm, _ = rb.tcp_pose_world()
                        ctx['release_meas'][key] = {
                            'out_mm': round(float(np.dot(np.asarray(pm, float) - p0, (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9))) * 1000, 1),
                            'up_mm': round((float(pm[2]) - float(p0[2])) * 1000, 1),
                            'ik_fail_ticks': int(ctx.get('release_ik_fail', {}).get(key, 0)),
                        }
                    done_hi = rb.set_arm_q_smooth(q_hi, 1.6, dt) and done_hi
            if dt_o >= 2.7 and 'release_logged' not in ctx:
                ctx['release_logged'] = True
                self.diag['release_meas'] = ctx.get('release_meas', {})
                print(f"[coop_runner] 손가락 빼기 실측: {ctx.get('release_meas', {})}", flush=True)
            if dt_o >= 2.7 and (done_hi or dt_o >= 6.0):
                bp, bq = self._bumper_pose(ctx)
                self.diag['released'] = {'xyz': [round(float(v), 4) for v in bp]}
                bL_xy, yaw_L = L.base_xy_yaw()
                bF_xy, yaw_F = F.base_xy_yaw()
                ryaw = math.radians(float(ctx['recv_st'].get('station_yaw_deg', 90.0)))
                v_r = np.array([math.cos(ryaw), math.sin(ryaw)], float)
                ctx['drv_L'] = MecanumFormationDriver(
                    bL_xy - 0.95 * v_r, yaw_L, v_max=0.45, pos_tol_m=0.06, yaw_tol_rad=math.radians(5.0),
                )
                ctx['drv_F'] = MecanumFormationDriver(
                    bF_xy - 0.95 * v_r, yaw_F, v_max=0.45, pos_tol_m=0.06, yaw_tol_rad=math.radians(5.0),
                )
                ctx['stage_name'] = 'retreating'
                ctx['sim_t0'] = sim_now
                self._emit_phase(cid, PHASE_RETREATING)
            return

        if st == 'retreating':
            dt_r = sim_now - ctx['sim_t0']
            xy_L, yaw_L = L.base_xy_yaw()
            xy_F, yaw_F = F.base_xy_yaw()
            wL, okL, _, _ = ctx['drv_L'].compute(xy_L, yaw_L)
            wF, okF, _, _ = ctx['drv_F'].compute(xy_F, yaw_F)
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            if dt_r < 1.1:
                L.hold_current_arm()
                F.hold_current_arm()
                d_arm_L = d_arm_F = False
            elif dt_r < 2.4:
                L.set_arm_q_smooth(_HIGH_OUT_L, 1.6, dt)
                F.set_arm_q_smooth(_HIGH_OUT_F, 1.6, dt)
                d_arm_L = d_arm_F = False
            else:
                d_arm_L = L.set_arm_q_smooth(_TRAVEL_Q, 1.7, dt)
                d_arm_F = F.set_arm_q_smooth(_TRAVEL_Q, 1.7, dt)
            if ((okL and okF) or dt_r >= 4.5) and ((d_arm_L and d_arm_F) or dt_r >= 4.2):
                L.stop_wheels()
                F.stop_wheels()
                ctx['place_ok'], ctx['place_note'] = self._check_placed(ctx)
                rx = float(ctx['recv_st']['xy'][0])
                lh, fh = ctx['lhome'], ctx['fhome']
                if ctx.get('use_nav2', False):
                    # 수령 거치대 앞 좁은 골목에서 중앙 복도(-1.60m)까지만 평행 후진 이탈한 뒤 Nav2(/<rid>/move_to)에 복귀 인계
                    ret_wps = [
                        ((rx - 1.24, -1.60, -math.pi / 2.0), (rx + 1.24, -1.60, -math.pi / 2.0)),
                    ]
                else:
                    ret_wps = [
                        ((rx - 1.24, -1.50, -math.pi / 2.0), (rx + 1.24, -1.50, -math.pi / 2.0)),
                        ((lh[0], -4.20, lh[2]), (fh[0], -4.20, fh[2])),
                        (lh, fh),
                    ]
                ctx['ret_wps'] = ret_wps
                ctx['wp_idx'] = 0
                ctx['drv_L'] = MecanumFormationDriver(ret_wps[0][0][:2], ret_wps[0][0][2], v_max=self.free_gather_v, w_max=0.90, pos_tol_m=0.10, yaw_tol_rad=math.radians(6.0))
                ctx['drv_F'] = MecanumFormationDriver(ret_wps[0][1][:2], ret_wps[0][1][2], v_max=self.free_gather_v, w_max=0.90, pos_tol_m=0.10, yaw_tol_rad=math.radians(6.0))
                ctx['sim_t0'] = sim_now
                ctx['stage_name'] = 'returning'
                if not ctx.get('use_nav2', False):
                    self._emit_phase(cid, PHASE_RETURNING)
            return

        if st == 'returning':
            dt_ret = sim_now - ctx['sim_t0']
            L.set_arm_q_smooth(_TRAVEL_Q, 1.6, dt)
            F.set_arm_q_smooth(_TRAVEL_Q, 1.6, dt)
            xy_L, yaw_L = L.base_xy_yaw()
            xy_F, yaw_F = F.base_xy_yaw()
            wL, okL, _, _ = ctx['drv_L'].compute(xy_L, yaw_L)
            wF, okF, _, _ = ctx['drv_F'].compute(xy_F, yaw_F)
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            if (okL and okF) or dt_ret >= 12.0:
                ctx['wp_idx'] += 1
                ctx['sim_t0'] = sim_now
                if ctx['wp_idx'] < len(ctx['ret_wps']):
                    gL, gF = ctx['ret_wps'][ctx['wp_idx']]
                    ctx['drv_L'] = MecanumFormationDriver(gL[:2], gL[2], v_max=1.15, w_max=0.90, pos_tol_m=0.08, yaw_tol_rad=math.radians(6.0))
                    ctx['drv_F'] = MecanumFormationDriver(gF[:2], gF[2], v_max=1.15, w_max=0.90, pos_tol_m=0.08, yaw_tol_rad=math.radians(6.0))
                else:
                    use_nav2 = bool(ctx.get('use_nav2', False))
                    self._cleanup_active(ctx)
                    if not ctx.get('place_ok', False):
                        self._emit_done(cid, False, True, True, True, False, f"안착 검사 실패: {ctx.get('place_note', '')}")
                    elif use_nav2:
                        self._emit_nav2_return(cid, '수령_거치대_안착_및_복도_이탈_완료')
                    else:
                        self._emit_done(cid, True, True, True, True, False, '수령 거치대 안착·퇴각·충전소 복귀 완료')

    def close(self):
        if self._trace_f is not None:
            self._trace_f.close()
        self.node.destroy_node()
