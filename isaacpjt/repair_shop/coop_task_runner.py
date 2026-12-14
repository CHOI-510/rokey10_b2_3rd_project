"""본 장면(run_sim.py) 통합용 두 로봇 협동 범퍼 운반 실행기 (PR #36 물리 협동 ↔ PR #37 관제 액션).

표준 메시지(std_msgs/String)만 사용하여 cooperative_bridge_server 와 통신한다:
  구독 /coop_cmd    : "<cid> start <task_id> <leader> <follower> <pickup> <receiving> <leader_home> <follower_home>"
                      "<cid> stop"
  발행 /coop_result : "<cid> phase <phase_uint8> <leader_stopped> <follower_stopped>"
                      "<cid> ok 1 1 1 0 <메시지>"
                      "<cid> fail <l_stop> <f_stop> <ret_home> <at_pickup> <메시지>"

단계(CooperativeTransport.Feedback 과 일치):
  1 = GATHERING    : 충전소 → 중앙 무장애 통로(y=-1.5m) → 빨간 표시 구역 픽업 거치대(-13.2, 9.4) 집결 · D455/ICP 인식 · 양옆 마찰 파지 · 부양
  2 = TRANSPORTING : 폐쇄사슬(LeaderFollowerCoordinator) + 대형 제어(FormationTransportController)로
                     y=-1.5m 통로를 경유하여 요청된 리프트 작업자 트레이 옆 수령 거치대(lift_1: 4.3,5.6 / lift_2: 15.3,5.6)까지 운반
  3 = SEATING      : 수령 거치대 수직 하강 · 그리퍼 개방 · 안착 확인
  4 = RETREATING   : 양 로봇 직선 후진 퇴각 및 팔 안전 주행 자세(_TRAVEL_Q / _HOME) 접기
  5 = RETURNING    : 통로를 따라 각자 충전소(leader_home, follower_home) 복귀 및 정지
  6 = STOPPING     : 취소/비상정지 시 양 베이스·팔 즉시 감속 정지 및 정지 확인 응답
"""
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
COOP_DIR = HERE / 'coop'
if str(COOP_DIR) not in sys.path:
    sys.path.insert(0, str(COOP_DIR))

from arm_link import q_inv, q_mul, q_rot, world_pose  # noqa: E402
from dual_grasp_planner import (  # noqa: E402
    compute_adaptive_flank_goals,
    compute_optimal_wing_grasp,
    load_cad_bumper_vertices,
    register_cad_to_seg_points,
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
    """run_sim.py 활성 로봇 1대에 대한 메카넘 바퀴 + UR10e IK + 2F-140 직접 제어 핸들."""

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

    def set_arm_q_smooth(self, q_target: np.ndarray, max_speed_rad_s: float = 1.4) -> bool:
        dt = float(self.world.get_physics_dt())
        cur = self.art.get_dof_position_targets(dof_indices=self.arm_idx).numpy()[0].astype(float)
        step = np.clip(np.asarray(q_target, float) - cur, -max_speed_rad_s * dt, max_speed_rad_s * dt)
        self.art.set_dof_position_targets(cur + step, dof_indices=self.arm_idx)
        meas = self.get_arm_q()
        return bool(np.max(np.abs(np.asarray(q_target, float) - meas)) < np.deg2rad(2.2))

    def hold_current_arm(self):
        q = self.get_arm_q()
        self.art.set_dof_position_targets(q, dof_indices=self.arm_idx)

    def set_finger_target(self, primary_rad: float):
        r = float(np.clip(primary_rad, self.finger_open_rad, self.finger_close_rad))
        targets = r * self.finger_gearing + self.finger_offsets
        self.art.set_dof_position_targets(targets, dof_indices=self.finger_idx)

    def solve_ik_tcp(self, pos_w: np.ndarray, R_w: np.ndarray, warm_start: Optional[np.ndarray] = None):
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
        return (np.asarray(q_sol, dtype=float), True) if ok else (seed, False)


class CoopTaskRunner:
    """run_sim.py 메인 루프 안에서 한 프레임씩 협동 범퍼 운반을 진행하는 비동기 상태기계."""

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

        # locations.yaml 충전소 좌표 매핑 (sim_config robots.spawn 과 동일)
        self._homes = {
            'charge_A': (-15.5, -7.7, math.pi / 2.0),
            'charge_B': (-12.5, -7.7, math.pi / 2.0),
            'charge_C': (-15.5, -10.3, math.pi / 2.0),
            'charge_D': (-12.5, -10.3, math.pi / 2.0),
        }
        print(f'[coop_runner] {COOP_CMD} 대기', flush=True)

    def _on_cmd(self, msg):
        parts = msg.data.strip().split()
        if len(parts) == 2 and parts[1] == 'stop':
            self._stops.add(parts[0])
            print(f'[coop_runner] ← {parts[0]} stop', flush=True)
            return
        if len(parts) == 9 and parts[1] == 'start':
            cid, _, task_id, lid, fid, pickup, receiving, lhome, fhome = parts
            self._queue.append((cid, task_id, lid, fid, pickup, receiving, lhome, fhome))
            print(f'[coop_runner] ← {cid} start {task_id} ({lid},{fid}) {pickup}->{receiving}', flush=True)

    def _emit_phase(self, cid: str, phase: int, l_stop: bool = False, f_stop: bool = False):
        self.pub.publish(self._String(data=f'{cid} phase {phase} {int(l_stop)} {int(f_stop)}'))

    def _emit_done(self, cid: str, ok: bool, l_stop: bool, f_stop: bool, ret_home: bool, at_pickup: bool, note: str):
        kind = 'ok' if ok else 'fail'
        text = f'{cid} {kind} {int(l_stop)} {int(f_stop)} {int(ret_home)} {int(at_pickup)} {note}'
        self.pub.publish(self._String(data=text))
        print(f'[coop_runner] → {text}', flush=True)

    def _get_handle(self, rid: str) -> _RuntimeCoopRobot:
        if rid not in self._handles:
            self._handles[rid] = _RuntimeCoopRobot(self.world, self.arms_by_name[rid].rcfg)
        return self._handles[rid]

    def _set_omnigraph_wheel_override(self, rcfg: dict, override: bool):
        """협동 직접 바퀴 구동 중에는 OmniGraph Command->Actuation 연결 충돌을 방지한다."""
        graph = rcfg.get('graph')
        if not graph:
            return
        try:
            import omni.usd
            from pxr import Sdf, Usd
            stage = omni.usd.get_context().get_stage()
            cmd_prim = stage.GetPrimAtPath(f'{graph}/Command')
            if cmd_prim and cmd_prim.IsValid():
                with Usd.EditContext(stage, stage.GetSessionLayer()):
                    topic_attr = cmd_prim.GetAttribute('inputs:topicName')
                    if topic_attr:
                        topic_attr.Set('cmd_vel_coop_paused' if override else 'cmd_vel')
        except Exception as exc:  # noqa: BLE001
            print(f'[coop_runner] warn: graph override ({graph}): {exc}', flush=True)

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
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=0.0)

        if self._active is None:
            if not self._queue:
                return
            cid, task_id, lid, fid, pickup_loc, recv_loc, lhome, fhome = self._queue.pop(0)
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
            self._set_omnigraph_wheel_override(L.rcfg, True)
            self._set_omnigraph_wheel_override(F.rcfg, True)

            pickup_st, recv_st = self._resolve_stands(recv_loc)
            px, py = float(pickup_st['xy'][0]), float(pickup_st['xy'][1])
            st_yaw = math.radians(float(pickup_st.get('station_yaw_deg', 90.0)))

            # 양옆 파지 정차 목표 계산 (yaw=+90° 기준 Leader 우측 x+1.24, Follower 좌측 x-1.24, y-0.62)
            v_st = np.array([math.cos(st_yaw), math.sin(st_yaw)], float)
            u_st = np.array([math.sin(st_yaw), -math.cos(st_yaw)], float)
            c_st = np.array([px, py], float)
            flank_L = c_st + 1.24 * u_st - 0.62 * v_st
            flank_F = c_st - 1.24 * u_st - 0.62 * v_st

            # 충전소 -> 중앙 서쪽 통로(-14.4/-12.2, -1.5) -> 픽업 측면 정차
            gather_wps = [
                ((-12.3, -1.50, math.pi / 2.0), (-14.5, -1.50, math.pi / 2.0)),
                ((flank_L[0], flank_L[1] - 1.20, st_yaw), (flank_F[0], flank_F[1] - 1.20, st_yaw)),
                ((flank_L[0], flank_L[1], st_yaw), (flank_F[0], flank_F[1], st_yaw)),
            ]

            self._active = {
                'cid': cid,
                'task_id': task_id,
                'L': L,
                'F': F,
                'lhome': self._homes.get(lhome, tuple(L.rcfg['spawn'])),
                'fhome': self._homes.get(fhome, tuple(F.rcfg['spawn'])),
                'pickup_st': pickup_st,
                'recv_st': recv_st,
                'st_yaw': st_yaw,
                'stage_name': 'gather_drive',
                'wp_idx': 0,
                'gather_wps': gather_wps,
                'drv_L': MecanumFormationDriver(gather_wps[0][0][:2], gather_wps[0][0][2], v_max=0.45),
                'drv_F': MecanumFormationDriver(gather_wps[0][1][:2], gather_wps[0][1][2], v_max=0.45),
                'at_pickup': True,
                't_stage': time.monotonic(),
                'sim_t0': float(self.world.current_time),
            }
            self._emit_phase(cid, PHASE_GATHERING)
            return

        ctx = self._active
        cid = ctx['cid']
        L: _RuntimeCoopRobot = ctx['L']
        F: _RuntimeCoopRobot = ctx['F']

        # 취소 / 비상정지 즉시 처리
        if cid in self._stops and ctx['stage_name'] != 'stopping':
            ctx['stage_name'] = 'stopping'
            ctx['t_stage'] = time.monotonic()
            L.stop_wheels()
            F.stop_wheels()
            L.hold_current_arm()
            F.hold_current_arm()
            self._emit_phase(cid, PHASE_STOPPING, False, False)

        try:
            self._step_active(ctx)
        except Exception as exc:  # noqa: BLE001
            L.stop_wheels()
            F.stop_wheels()
            self._cleanup_active(ctx)
            self._emit_done(cid, False, True, True, False, ctx['at_pickup'], f'협동 실행 예외: {exc}')

    def _cleanup_active(self, ctx: dict):
        L, F = ctx['L'], ctx['F']
        L.stop_wheels()
        F.stop_wheels()
        self._set_omnigraph_wheel_override(L.rcfg, False)
        self._set_omnigraph_wheel_override(F.rcfg, False)
        self.arms_by_name[L.name].coop_locked = False
        self.arms_by_name[F.name].coop_locked = False
        self.arms_by_name[L.name]._start_home()
        self.arms_by_name[F.name]._start_home()
        self._active = None

    def _step_active(self, ctx: dict):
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
            self._emit_phase(cid, PHASE_STOPPING, l_stopped, f_stopped)
            if (l_stopped and f_stopped) or (time.monotonic() - ctx['t_stage'] > 2.5):
                at_pickup = ctx['at_pickup']
                self._cleanup_active(ctx)
                self._emit_done(cid, False, True, True, False, at_pickup, '취소/정지 요청 · 양쪽 정지 확인')
            return

        if st == 'gather_drive':
            L.set_arm_q_smooth(_TRAVEL_Q)
            F.set_arm_q_smooth(_TRAVEL_Q)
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
                    gL, gF = ctx['gather_wps'][ctx['wp_idx']]
                    ctx['drv_L'] = MecanumFormationDriver(gL[:2], gL[2], v_max=0.40)
                    ctx['drv_F'] = MecanumFormationDriver(gF[:2], gF[2], v_max=0.40)
                else:
                    L.stop_wheels()
                    F.stop_wheels()
                    self._plan_wing_grasp(ctx)
                    ctx['stage_name'] = 'grasp_pre'
                    ctx['sim_t0'] = sim_now
            return

        if st == 'grasp_pre':
            L.stop_wheels()
            F.stop_wheels()
            qL, okL = L.solve_ik_tcp(ctx['p_L_grasp'] + np.array([0.0, 0.0, 0.14]), ctx['R_L_grasp'], _GRASP_SEED_RAISED_Q)
            qF, okF = F.solve_ik_tcp(ctx['p_F_grasp'] + np.array([0.0, 0.0, 0.14]), ctx['R_F_grasp'], _GRASP_SEED_RAISED_Q)
            if not (okL and okF):
                raise RuntimeError('범퍼 상공 접근 자세 IK 해 없음')
            dL = L.set_arm_q_smooth(qL)
            dF = F.set_arm_q_smooth(qF)
            if dL and dF:
                ctx['stage_name'] = 'grasp_descend'
                ctx['sim_t0'] = sim_now
            return

        if st == 'grasp_descend':
            qL, _ = L.solve_ik_tcp(ctx['p_L_grasp'], ctx['R_L_grasp'])
            qF, _ = F.solve_ik_tcp(ctx['p_F_grasp'], ctx['R_F_grasp'])
            dL = L.set_arm_q_smooth(qL, max_speed_rad_s=0.8)
            dF = F.set_arm_q_smooth(qF, max_speed_rad_s=0.8)
            if (dL and dF) or (sim_now - ctx['sim_t0'] > 3.5):
                ctx['stage_name'] = 'grasp_close'
                ctx['sim_t0'] = sim_now
            return

        if st == 'grasp_close':
            # 양 패드 안착 + 정적 탄성 예압(preload 0.032 rad) 마찰 파지
            L.set_finger_target(L.finger_close_rad)
            F.set_finger_target(F.finger_close_rad)
            if sim_now - ctx['sim_t0'] >= 1.4:
                rL = min(L.finger_close_rad, L.get_finger_rad() + 0.032)
                rF = min(F.finger_close_rad, F.get_finger_rad() + 0.032)
                L.set_finger_target(rL)
                F.set_finger_target(rF)
                pLm, RLm = L.tcp_pose_world()
                pFm, RFm = F.tcp_pose_world()
                coord = LeaderFollowerCoordinator(AdmittanceConfig())
                coord.lock_closed_chain(pLm, RLm, pFm, RFm)
                ctx['coord'] = coord
                ctx['p_L_pick'] = pLm.copy()
                ctx['R_L_pick'] = RLm.copy()
                ctx['stage_name'] = 'coop_lift'
                ctx['sim_t0'] = sim_now
            return

        if st == 'coop_lift':
            s = min_jerk((sim_now - ctx['sim_t0']) / 2.2)
            p_des = ctx['p_L_pick'] + np.array([0.0, 0.0, 0.18 * s])
            R_des = ctx['R_L_pick']
            qL, _ = L.solve_ik_tcp(p_des, R_des)
            L.set_arm_q_smooth(qL, max_speed_rad_s=1.0)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].compute_follower_target(
                pLm, RLm, pFm, float(self.world.get_physics_dt()),
            )
            qF, _ = F.solve_ik_tcp(pF_des, RF_des)
            F.set_arm_q_smooth(qF, max_speed_rad_s=1.1)
            if sim_now - ctx['sim_t0'] >= 2.6:
                ctx['at_pickup'] = False
                bL_xy, yaw_L = L.base_xy_yaw()
                bF_xy, yaw_F = F.base_xy_yaw()
                ft = FormationTransportController(v_max=0.34, w_max=0.32)
                ft.lock_formation(
                    bL_xy, yaw_L, bF_xy, yaw_F, p_des, R_des,
                    est_bumper_xy=np.asarray(ctx['pickup_st']['xy'], float),
                    est_bumper_v_axis=np.array([math.cos(ctx['st_yaw']), math.sin(ctx['st_yaw'])], float),
                )
                rx, ry = float(ctx['recv_st']['xy'][0]), float(ctx['recv_st']['xy'][1])
                ryaw = math.radians(float(ctx['recv_st'].get('station_yaw_deg', 90.0)))
                # TransferStation(-10.8..-9.2, 1.5..3.5) 및 Station1/2 우회 중앙 통로(y=-1.5m) 경유
                corridor_wps = [
                    (-13.40, -1.50, math.pi / 2.0),
                    (rx, -1.50, ryaw),
                ]
                segs = ft.plan_waypoints_to_place(
                    np.array([rx, ry], float), ryaw,
                    retreat_m=0.95, v_cruise=0.28, w_cruise=0.18,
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
            wL, wF, pL_des, RL_des, _ = ctx['ft'].step_segment(
                tau, dur, seg['c_start'], seg['dtheta_start'], seg['c_end'], seg['dtheta_end'],
                bL_xy, yaw_L, bF_xy, yaw_F,
            )
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            qL, _ = L.solve_ik_tcp(pL_des, RL_des)
            L.set_arm_q_smooth(qL, max_speed_rad_s=1.3)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].compute_follower_target(
                pLm, RLm, pFm, float(self.world.get_physics_dt()),
            )
            qF, _ = F.solve_ik_tcp(pF_des, RF_des)
            F.set_arm_q_smooth(qF, max_speed_rad_s=1.4)
            if tau >= 1.0:
                ctx['seg_idx'] += 1
                ctx['sim_t0'] = sim_now
                if ctx['seg_idx'] >= len(ctx['segments']):
                    L.stop_wheels()
                    F.stop_wheels()
                    ctx['p_L_top_dock'], ctx['R_L_top_dock'] = L.tcp_pose_world()
                    ctx['stage_name'] = 'seating'
                    self._emit_phase(cid, PHASE_SEATING)
            return

        if st == 'seating':
            L.stop_wheels()
            F.stop_wheels()
            dt_s = sim_now - ctx['sim_t0']
            s = min_jerk(min(1.0, dt_s / 2.2))
            p_des = ctx['p_L_top_dock'] - np.array([0.0, 0.0, 0.175 * s])
            R_des = ctx['R_L_top_dock']
            qL, _ = L.solve_ik_tcp(p_des, R_des)
            L.set_arm_q_smooth(qL, max_speed_rad_s=0.9)
            pLm, RLm = L.tcp_pose_world()
            pFm, _ = F.tcp_pose_world()
            pF_des, RF_des, _ = ctx['coord'].compute_follower_target(
                pLm, RLm, pFm, float(self.world.get_physics_dt()),
            )
            qF, _ = F.solve_ik_tcp(pF_des, RF_des)
            F.set_arm_q_smooth(qF, max_speed_rad_s=1.0)
            if dt_s >= 2.3:
                L.set_finger_target(L.finger_open_rad)
                F.set_finger_target(F.finger_open_rad)
            if dt_s >= 3.3:
                bL_xy, yaw_L = L.base_xy_yaw()
                bF_xy, yaw_F = F.base_xy_yaw()
                ryaw = math.radians(float(ctx['recv_st'].get('station_yaw_deg', 90.0)))
                v_r = np.array([math.cos(ryaw), math.sin(ryaw)], float)
                ctx['drv_L'] = MecanumFormationDriver(bL_xy - 0.95 * v_r, yaw_L, v_max=0.32)
                ctx['drv_F'] = MecanumFormationDriver(bF_xy - 0.95 * v_r, yaw_F, v_max=0.32)
                ctx['stage_name'] = 'retreating'
                ctx['sim_t0'] = sim_now
                self._emit_phase(cid, PHASE_RETREATING)
            return

        if st == 'retreating':
            d_arm_L = L.set_arm_q_smooth(_TRAVEL_Q, max_speed_rad_s=1.1)
            d_arm_F = F.set_arm_q_smooth(_TRAVEL_Q, max_speed_rad_s=1.1)
            xy_L, yaw_L = L.base_xy_yaw()
            xy_F, yaw_F = F.base_xy_yaw()
            wL, okL, _, _ = ctx['drv_L'].compute(xy_L, yaw_L)
            wF, okF, _, _ = ctx['drv_F'].compute(xy_F, yaw_F)
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            if okL and okF and d_arm_L and d_arm_F:
                L.stop_wheels()
                F.stop_wheels()
                rx = float(ctx['recv_st']['xy'][0])
                lh, fh = ctx['lhome'], ctx['fhome']
                ret_wps = [
                    ((rx + 1.24, -1.50, -math.pi / 2.0), (rx - 1.24, -1.50, -math.pi / 2.0)),
                    ((lh[0], -4.20, lh[2]), (fh[0], -4.20, fh[2])),
                    (lh, fh),
                ]
                ctx['ret_wps'] = ret_wps
                ctx['wp_idx'] = 0
                ctx['drv_L'] = MecanumFormationDriver(ret_wps[0][0][:2], ret_wps[0][0][2], v_max=0.45)
                ctx['drv_F'] = MecanumFormationDriver(ret_wps[0][1][:2], ret_wps[0][1][2], v_max=0.45)
                ctx['stage_name'] = 'returning'
                self._emit_phase(cid, PHASE_RETURNING)
            return

        if st == 'returning':
            L.set_arm_q_smooth(_TRAVEL_Q)
            F.set_arm_q_smooth(_TRAVEL_Q)
            xy_L, yaw_L = L.base_xy_yaw()
            xy_F, yaw_F = F.base_xy_yaw()
            wL, okL, _, _ = ctx['drv_L'].compute(xy_L, yaw_L)
            wF, okF, _, _ = ctx['drv_F'].compute(xy_F, yaw_F)
            L.set_wheel_rates(wL)
            F.set_wheel_rates(wF)
            if okL and okF:
                ctx['wp_idx'] += 1
                if ctx['wp_idx'] < len(ctx['ret_wps']):
                    gL, gF = ctx['ret_wps'][ctx['wp_idx']]
                    ctx['drv_L'] = MecanumFormationDriver(gL[:2], gL[2], v_max=0.42)
                    ctx['drv_F'] = MecanumFormationDriver(gF[:2], gF[2], v_max=0.42)
                else:
                    self._cleanup_active(ctx)
                    self._emit_done(cid, True, True, True, True, False, '수령 거치대 안착·퇴각·충전소 복귀 완료')

    def _plan_wing_grasp(self, ctx: dict):
        """범퍼 좌우 후방 날개 파지 목표 자세 산출 (실제 CAD 정합 또는 범퍼 월드 포즈 기반)."""
        bcfg = ((self.cfg.get('unified_env') or {}).get('bumper_transport') or {})
        bpath = bcfg.get('bumper_prim', '/World/coop_bumper')
        bp = world_pose(bpath)
        px, py = float(ctx['pickup_st']['xy'][0]), float(ctx['pickup_st']['xy'][1])
        pz = float(ctx['pickup_st'].get('top_z', 0.25)) + 0.16
        if bp is not None:
            px, py = float(bp[0][0]), float(bp[0][1])
            pz = max(pz, float(bp[0][2]) + 0.14)
        st_yaw = ctx['st_yaw']
        u_st = np.array([math.sin(st_yaw), -math.cos(st_yaw), 0.0], float)
        v_st = np.array([math.cos(st_yaw), math.sin(st_yaw), 0.0], float)
        c_w = np.array([px, py, pz], float)

        # 좌우 후방 개방 날개 파지 스팬(±0.845m) + 수직 하향 접근 자세
        ctx['p_L_grasp'] = c_w + 0.845 * u_st + 0.05 * v_st
        ctx['p_F_grasp'] = c_w - 0.845 * u_st + 0.05 * v_st
        R_down = np.column_stack((u_st, v_st, np.array([0.0, 0.0, -1.0], float)))
        ctx['R_L_grasp'] = R_down
        ctx['R_F_grasp'] = R_down

    def close(self):
        self.node.destroy_node()
