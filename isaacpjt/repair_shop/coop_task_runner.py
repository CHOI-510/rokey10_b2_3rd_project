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
import math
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

from arm_link import q_inv, q_mul, q_rot, world_pose  # noqa: E402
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

        self.art = Articulation(str(roots[0].GetPath()))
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

    def tcp_rot_for_canonical_grasp(self, R_world_from_canon: np.ndarray) -> np.ndarray:
        return np.asarray(R_world_from_canon, float) @ self.R_canon_in_tcp.T

    def shoulder_world(self) -> np.ndarray:
        p, _ = world_pose(self.ur_base)
        return np.asarray(p, dtype=float) + np.array([0.0, 0.0, 0.1807])

    def base_xy_yaw(self) -> Tuple[np.ndarray, float]:
        p, q = world_pose(self.base_link)
        return np.asarray(p[:2], dtype=float), _yaw_from_quat(q)

    def tcp_pose_world(self) -> Tuple[np.ndarray, np.ndarray]:
        p, q = world_pose(self.tcp_prim)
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
        step = np.clip(tgt - cur, -max_speed_rad_s * step_dt, max_speed_rad_s * step_dt)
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
        ub_p, ub_q = world_pose(self.ur_base)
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
        q_arr = np.asarray(q_sol, dtype=float)
        if not (np.all(q_arr >= lim[:, 0] - 1e-3) and np.all(q_arr <= lim[:, 1] + 1e-3)):
            return seed, False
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

        self._homes = {
            'charge_A': (-15.5, -7.7, math.pi / 2.0),
            'charge_B': (-12.5, -7.7, math.pi / 2.0),
            'charge_C': (-15.5, -10.3, math.pi / 2.0),
            'charge_D': (-12.5, -10.3, math.pi / 2.0),
        }
        print(f'[coop_runner] {COOP_CMD} 대기 (240Hz 물리 콜백 지원)', flush=True)

    def attach_physics(self, world):
        if self._physics_attached:
            return
        self._physics_attached = True
        world.add_physics_callback('coop_task_runner_240hz', self.step_physics)

    def _get_cad_vertices(self) -> np.ndarray:
        if self._cad_local is None:
            sonata = REPO_ROOT / 'repair_equipment' / 'asset' / 'Sonata_Maintenance_V5.usda'
            self._cad_local = load_cad_bumper_vertices(str(sonata))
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
            self._handles[rid] = _RuntimeCoopRobot(self.world, self.arms_by_name[rid].rcfg)
        return self._handles[rid]

    def _resolve_stands(self, receiving_loc: str) -> Tuple[dict, dict]:
        bcfg = ((self.cfg.get('unified_env') or {}).get('bumper_transport') or {})
        pickup = bcfg.get('pickup_stand') or {'xy': [-13.20, 9.40], 'top_z': 0.25, 'station_yaw_deg': 90.0}
        recvs = bcfg.get('receiving_stands') or {}
        if receiving_loc in recvs:
            recv = recvs[receiving_loc]
        elif 'lift_2' in receiving_loc and 'lift_2_tray' in recvs:
            recv = recvs['lift_2_tray']
        else:
            recv = recvs.get('lift_1_tray') or {'xy': [4.30, 5.60], 'top_z': 0.25, 'station_yaw_deg': 90.0}
        return pickup, recv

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

            pickup_st, recv_st = self._resolve_stands(recv_loc)
            bcfg = ((self.cfg.get('unified_env') or {}).get('bumper_transport') or {})
            bpath = bcfg.get('bumper_rb_prim') or bcfg.get('bumper_prim', '/World/coop_bumper')
            bp_pose = world_pose(bpath)
            if bp_pose is not None:
                bp_xy, bp_yaw = bp_pose[0][:2], _yaw_from_quat(bp_pose[1])
            else:
                bp_xy = np.asarray(pickup_st['xy'], float)[:2]
                bp_yaw = math.radians(float(pickup_st.get('station_yaw_deg', 90.0)) - 180.0)

            # PR #36 compute_adaptive_flank_goals: Leader 좌측(-14.44), Follower 우측(-11.96)
            goal_L, goal_F = compute_adaptive_flank_goals(bp_xy, bp_yaw, half_flank_m=1.24, setback_m=0.62)
            st_yaw = float(goal_L[2])
            use_nav2 = (mode == 'start_nav2')

            if use_nav2:
                # Nav2(/<rid>/move_to)가 이미 집결 대기 지점(-14.44/-11.96, 7.20)까지 주행 완료 → 최종 1.5m 측면 정밀 도킹만 수행
                gather_wps = [
                    ((goal_L[0], goal_L[1], st_yaw), (goal_F[0], goal_F[1], st_yaw)),
                ]
                init_spd, init_tol = 0.45, 0.025
            else:
                gather_wps = [
                    ((-14.60, -1.50, math.pi / 2.0), (-12.20, -1.50, math.pi / 2.0)),
                    ((goal_L[0], goal_L[1] - 1.20, st_yaw), (goal_F[0], goal_F[1] - 1.20, st_yaw)),
                    ((goal_L[0], goal_L[1], st_yaw), (goal_F[0], goal_F[1], st_yaw)),
                ]
                init_spd, init_tol = 1.15, 0.08

            self._active = {
                'cid': cid,
                'use_nav2': use_nav2,
                'task_id': task_id,
                'L': L,
                'F': F,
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
            if not use_nav2:
                self._emit_phase(cid, PHASE_GATHERING)
            return

        if not self._physics_attached:
            self.step_physics(float(self.world.get_physics_dt()))

    def step_physics(self, dt: float):
        """매 1/240s 물리 서브스텝마다 호출되어 무진동 관절 보간·폐쇄사슬 IK·메카넘 제어를 수행한다."""
        ctx = self._active
        if ctx is None:
            return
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
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            L.stop_wheels()
            F.stop_wheels()
            at_pickup = bool(ctx.get('at_pickup', False))
            self._cleanup_active(ctx)
            self._emit_done(cid, False, True, True, False, at_pickup, f'협동 실행 예외: {exc}')

    def _cleanup_active(self, ctx: dict):
        L, F = ctx['L'], ctx['F']
        L.stop_wheels()
        F.stop_wheels()
        self.arms_by_name[L.name].coop_locked = False
        self.arms_by_name[F.name].coop_locked = False
        if hasattr(self.arms_by_name[L.name].motion, 'coop_paused'):
            self.arms_by_name[L.name].motion.coop_paused = False
        if hasattr(self.arms_by_name[F.name].motion, 'coop_paused'):
            self.arms_by_name[F.name].motion.coop_paused = False
        self.arms_by_name[L.name]._start_home()
        self.arms_by_name[F.name]._start_home()
        self._active = None

    def _plan_wing_grasp(self, ctx: dict):
        """PR #36 검증 완료된 compute_optimal_wing_grasp (42mm 깊이 진입) 로 후방 개방 날개 양팔 파지 자세를 산출한다."""
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']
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

        if plan.reason == 'ok_wing':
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
        print(
            f'[coop_runner] 파지 계획 완료 ({plan.reason}): span={plan.span_m:.3f}m, '
            f'thick=({plan.thickness_leader_m*1000:.1f},{plan.thickness_follower_m*1000:.1f})mm',
            flush=True,
        )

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

    def _step_active(self, ctx: dict, dt: float):
        cid = ctx['cid']
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']
        st = ctx['stage_name']
        sim_now = float(self.world.current_time)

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
                    tol = 0.025 if is_last else 0.10
                    spd = 0.45 if is_last else 1.15
                    ctx['drv_L'] = MecanumFormationDriver(gL[:2], gL[2], v_max=spd, w_max=0.85, pos_tol_m=tol)
                    ctx['drv_F'] = MecanumFormationDriver(gF[:2], gF[2], v_max=spd, w_max=0.85, pos_tol_m=tol)
                else:
                    L.stop_wheels()
                    F.stop_wheels()
                    self._plan_wing_grasp(ctx)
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
            dL = L.set_arm_q_smooth(ctx['qL_pre'], 1.3, dt)
            dF = F.set_arm_q_smooth(ctx['qF_pre'], 1.3, dt)
            if (dL and dF) or (sim_now - ctx['sim_t0'] > 4.0):
                ctx['qL_hold'] = L.get_arm_q()
                ctx['qF_hold'] = F.get_arm_q()
                ctx['stage_name'] = 'leader_slide'
                ctx['sim_t0'] = sim_now
            return

        if st == 'leader_slide':
            L.stop_wheels()
            F.stop_wheels()
            s = min_jerk(min(1.0, (sim_now - ctx['sim_t0']) / 1.4))
            p_cur = (1.0 - s) * ctx['pL_pre'] + s * ctx['pL_grasp']
            qL, ok = L.solve_ik_tcp(p_cur, ctx['RL_grasp'])
            if ok:
                ctx['qL_hold'] = qL
            L.set_arm_q_smooth(ctx['qL_hold'], 1.15, dt)
            F.set_arm_q_smooth(ctx['qF_pre'], 0.9, dt)
            if sim_now - ctx['sim_t0'] >= 1.55:
                ctx['stage_name'] = 'follower_slide'
                ctx['sim_t0'] = sim_now
            return

        if st == 'follower_slide':
            L.stop_wheels()
            F.stop_wheels()
            s = min_jerk(min(1.0, (sim_now - ctx['sim_t0']) / 1.4))
            p_cur = (1.0 - s) * ctx['pF_pre'] + s * ctx['pF_grasp']
            qF, ok = F.solve_ik_tcp(p_cur, ctx['RF_grasp'])
            if ok:
                ctx['qF_hold'] = qF
            L.set_arm_q_smooth(ctx['qL_hold'], 0.9, dt)
            F.set_arm_q_smooth(ctx['qF_hold'], 1.15, dt)
            if sim_now - ctx['sim_t0'] >= 1.55:
                pLm, _ = L.tcp_pose_world()
                pFm, _ = F.tcp_pose_world()
                err_L = float(np.linalg.norm(pLm - ctx['pL_grasp']))
                err_F = float(np.linalg.norm(pFm - ctx['pF_grasp']))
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
                rL = min(hold_cap, l_stall + 0.038)
                rF = min(hold_cap, f_stall + 0.038)
                L.set_finger_target(rL)
                F.set_finger_target(rF)
                ctx['preload_locked'] = True
                print(
                    f'[coop_runner] 정지각 예압 잠금: L_stall={l_stall:.4f}->{rL:.4f} rad, '
                    f'F_stall={f_stall:.4f}->{rF:.4f} rad',
                    flush=True,
                )
            elif dt_c >= 1.55:
                pLm, RLm = L.tcp_pose_world()
                pFm, RFm = F.tcp_pose_world()
                coord = LeaderFollowerCoordinator(
                    AdmittanceConfig(enabled=True, kp_xy=0.35, lpf_alpha=0.12, max_comp_xy_m=0.015, stiff_z=True)
                )
                coord.lock_grasp_relation(pLm, RLm, pFm, RFm)
                ctx['coord'] = coord
                ctx['stage_name'] = 'coop_lift'
                ctx['sim_t0'] = sim_now
            return

        if st == 'coop_lift':
            L.stop_wheels()
            F.stop_wheels()
            s = min(1.0, (sim_now - ctx['sim_t0']) / 2.2)
            p_des, R_des = ctx['coord'].leader_lift_target(s, 0.18)
            qL, okL = L.solve_ik_tcp(p_des, R_des)
            if okL:
                L.set_arm_q_smooth(qL, 1.15, dt)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].follower_target_from_leader(pLm, RLm, pFm)
            qF, okF = F.solve_ik_tcp(pF_des, RF_des)
            if okF:
                F.set_arm_q_smooth(qF, 1.25, dt)
            if sim_now - ctx['sim_t0'] >= 2.5:
                bp_now = world_pose(ctx['bpath'])
                dz_b = float(bp_now[0][2]) - float(ctx.get('bumper_z0', 0.45)) if bp_now is not None else 0.0
                if dz_b < 0.06:
                    raise RuntimeError(f'범퍼 부양 미확인 (dz={dz_b*1000:.1f}mm < 60mm)')
                ctx['at_pickup'] = False
                bL_xy, yaw_L = L.base_xy_yaw()
                bF_xy, yaw_F = F.base_xy_yaw()
                ft = FormationTransportController(kp_xy=1.65, kp_rel=0.88, kp_yaw=2.1, v_max=0.45, w_max=0.34)
                plan = ctx['plan']
                ft.lock_formation(
                    bL_xy, yaw_L, bF_xy, yaw_F, p_des, R_des,
                    est_bumper_xy=np.asarray(plan.frame_origin_world[:2], float),
                    est_bumper_v_axis=np.asarray(plan.front_axis_world[:2], float),
                )
                rx, ry = float(ctx['recv_st']['xy'][0]), float(ctx['recv_st']['xy'][1])
                ryaw = math.radians(float(ctx['recv_st'].get('station_yaw_deg', 90.0)))
                corridor_wps = [
                    (-13.40, -1.50, math.pi / 2.0),
                    (rx, -1.50, ryaw),
                ]
                segs = ft.plan_waypoints_to_place(
                    np.array([rx, ry], float), ryaw,
                    retreat_m=0.95, v_cruise=0.34, w_cruise=0.20,
                    corridor_waypoints=corridor_wps,
                )
                ctx['ft'] = ft
                ctx['segments'] = segs
                ctx['seg_idx'] = 0
                ctx['sim_t0'] = sim_now
                ctx['stage_name'] = 'transport'
                self._emit_phase(cid, PHASE_TRANSPORTING)
            return

        if st == 'transport':
            seg = ctx['segments'][ctx['seg_idx']]
            dur = float(seg['duration_s'])
            tau = min(1.0, (sim_now - ctx['sim_t0']) / max(dur, 0.1))
            bL_xy, yaw_L = L.base_xy_yaw()
            bF_xy, yaw_F = F.base_xy_yaw()
            wL, wF, pL_des, RL_des, fdiag = ctx['ft'].step_segment(
                tau, dur, seg['c_start'], seg['dtheta_start'], seg['c_end'], seg['dtheta_end'],
                bL_xy, yaw_L, bF_xy, yaw_F,
            )
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].follower_target_from_leader(
                pLm, RLm, pFm, dtheta_override=fdiag['form_dtheta_rad'],
            )
            qL, okL = L.solve_ik_tcp(pL_des, RL_des)
            qF, okF = F.solve_ik_tcp(pF_des, RF_des)
            if okL:
                L.set_arm_q_smooth(qL, 2.2, dt)
            if okF:
                F.set_arm_q_smooth(qF, 2.2, dt)
            if tau >= 1.0:
                ctx['seg_idx'] += 1
                ctx['sim_t0'] = sim_now
                if ctx['seg_idx'] >= len(ctx['segments']):
                    ctx['stage_name'] = 'dock_settle'
            return

        if st == 'dock_settle':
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
            qL, okL = L.solve_ik_tcp(pL_des, RL_des)
            qF, okF = F.solve_ik_tcp(pF_des, RF_des)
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
            s = min_jerk(min(1.0, dt_s / 2.2))
            p_des, R_des, dtheta_low = ctx['ft'].leader_target_from_measured_bases(
                ctx['bL_dock_xy'], ctx['bF_dock_xy'], obj_dz=-0.18 * s,
            )
            qL, okL = L.solve_ik_tcp(p_des, R_des)
            if okL:
                L.set_arm_q_smooth(qL, 1.3, dt)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].follower_target_from_leader(
                pLm, RLm, pFm, dtheta_override=dtheta_low,
            )
            qF, okF = F.solve_ik_tcp(pF_des, RF_des)
            if okF:
                F.set_arm_q_smooth(qF, 1.3, dt)
            if dt_s >= 2.3:
                L.set_finger_target(L.finger_open_rad)
                F.set_finger_target(F.finger_open_rad)
            if dt_s >= 3.1:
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
                ctx['drv_L'] = MecanumFormationDriver(ret_wps[0][0][:2], ret_wps[0][0][2], v_max=1.15, w_max=0.90, pos_tol_m=0.10, yaw_tol_rad=math.radians(6.0))
                ctx['drv_F'] = MecanumFormationDriver(ret_wps[0][1][:2], ret_wps[0][1][2], v_max=1.15, w_max=0.90, pos_tol_m=0.10, yaw_tol_rad=math.radians(6.0))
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
                    if use_nav2:
                        self._emit_nav2_return(cid, '수령_거치대_안착_및_복도_이탈_완료')
                    else:
                        self._emit_done(cid, True, True, True, True, False, '수령 거치대 안착·퇴각·충전소 복귀 완료')

    def close(self):
        self.node.destroy_node()
