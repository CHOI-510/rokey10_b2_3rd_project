"""Isaac Sim의 UR10e와 2F-140을 한 프레임씩 제어한다."""

import numpy as np

from arm_link import q_inv, q_mul, q_rot, world_pose
from shop_config import robot_model

# 전방 공구 테이블(0.80m) 및 후방 베이스 트레이(z≈0.31m) 시드 + 측면 수평 파지(드릴) · 흡착 전방 하향 시드 지원
_GRASP_SEED = np.deg2rad([22, -65, 68, 87, 90, -22])
_SUCTION_FRONT_SEED = np.deg2rad([0, -65, 75, -100, -90, 0])
_REAR_TRAY_SEED = np.deg2rad([160, -65, 95, 60, 90, 0])
_SIDE_FRONT_SEED = np.deg2rad([20, -70, 95, -115, -90, 0])
_SIDE_REAR_SEED = np.deg2rad([120, -70, 95, -115, -90, 0])
_MODEL = robot_model()
_HOME = np.deg2rad(_MODEL['home_deg'])


class ArmMotion:
    def __init__(self, world, robot_cfg, cfg):
        self.world = world
        self.robot_cfg = robot_cfg
        # Live gripper counters were calibrated at the previous 30 Hz loop.
        # Standalone callers retain their original sample counts.
        self._live_timing = bool(cfg.get('_live_timing', False))
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.robot = None
        self._close_ticks = 0
        self._stall_ticks = 0
        self._finger_hist = []
        self._gripping = False
        self._ik_prev = None
        self._ik_key = None

    def _gripper_samples(self, legacy_samples):
        if not self._live_timing:
            return legacy_samples
        return max(1, round(legacy_samples / (30.0 * self.world.get_rendering_dt())))

    def _initialize(self):
        import omni.usd
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver, interface_config_loader
        from pxr import PhysxSchema, Usd, UsdPhysics

        stage = omni.usd.get_context().get_stage()
        root = stage.GetPrimAtPath(self.robot_cfg['prim'])
        tcp = world_pose(self.robot_cfg['tcp_prim'])
        if not root.IsValid() or tcp is None:
            raise ValueError('로봇 또는 TCP prim을 찾을 수 없습니다')

        prims = list(Usd.PrimRange(root))
        roots = [prim for prim in prims if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if len(roots) != 1:
            raise ValueError(f'로봇 아래 articulation root가 {len(roots)}개입니다')

        robot = Articulation(str(roots[0].GetPath()))
        policy = _MODEL['motion_policy']
        config = interface_config_loader.load_supported_motion_policy_config(policy['robot'], policy['policy'])
        self.ik = LulaKinematicsSolver(config['robot_description_path'], config['urdf_path'])
        prefix = 'ur_' if 'ur_shoulder_pan_joint' in robot.dof_names else ''
        self.arm = np.array([robot.dof_names.index(prefix + name)
                             for name in self.ik.get_joint_names()], dtype=np.int32)
        lower, upper = robot.get_dof_limits()
        self.limits = np.column_stack((lower.numpy()[0], upper.numpy()[0]))

        if self.robot_cfg.get('hardware') != 'suction':
            finger_name = _MODEL['wrist_finger_joint']
            finger_index = robot.dof_names.index(finger_name)
            finger_path = next(prim.GetPath() for prim in prims if prim.GetName() == finger_name)
            opened, closed = self.limits[finger_index]
            if not np.isfinite([opened, closed]).all() or not 0 < closed - opened < np.pi:
                raise ValueError(f'2F-140 finger limits: {opened}, {closed}')
            self.close_threshold = closed
            if self.attach:
                # 소환 파지는 손가락에 닫힘이 보이면 다음 단계로 진행한다.
                # drive 오차를 감안해 완료 각도보다 조금 더 닫히도록 지시한다.
                self.close_threshold = opened + 0.4 * (closed - opened)
                closed = opened + 0.7 * (closed - opened)

            # 일부 USD에는 mimic 관절에도 drive가 있다. 이 drive가 주 관절과
            # 서로 반대 방향으로 당기지 않도록 같은 파지 위치를 지시한다.
            finger_indices = [finger_index]
            gearing, offsets = [1.0], [0.0]
            for prim in prims:
                drive = UsdPhysics.DriveAPI(prim, 'angular')
                mimic = PhysxSchema.PhysxMimicJointAPI(prim, 'rotX')
                if drive and mimic and finger_path in mimic.GetReferenceJointRel().GetTargets():
                    finger_indices.append(robot.dof_names.index(str(prim.GetName())))
                    gearing.append(-mimic.GetGearingAttr().Get())
                    offsets.append(-np.deg2rad(mimic.GetOffsetAttr().Get()))
            self.finger = np.array(finger_indices, dtype=np.int32)
            self.opened = opened * np.asarray(gearing) + offsets
            self.closed = closed * np.asarray(gearing) + offsets

        links = {str(prim.GetName()): str(prim.GetPath()) for prim in prims}
        self.base = links[prefix + 'base_link']
        tool_pos, tool_quat = world_pose(links[prefix + 'tool0'])
        self.tcp_offset = q_rot(q_inv(tool_quat), tcp[0] - tool_pos)
        self.tcp_rotation = q_mul(q_inv(tool_quat), tcp[1])
        self.robot = robot

    def _ready(self):
        if self.robot is None:
            try:
                self._initialize()
            except (AssertionError, ImportError, KeyError, RuntimeError, StopIteration, ValueError) as exc:
                print(f'[arm_motion] {self.robot_cfg["prim"]}: {exc}', flush=True)
                return False
        return True

    def _positions(self, indices):
        return self.robot.get_dof_positions(dof_indices=indices).numpy()[0]

    def _command(self, indices, target, speed_rad_s: float = 0.0):
        previous = self.robot.get_dof_position_targets(dof_indices=indices).numpy()[0]
        if speed_rad_s <= 0.0:
            if indices is self.finger:
                speed_rad_s = 1.1
            elif self._gripping and not self.attach:
                speed_rad_s = 0.80
            else:
                speed_rad_s = 2.2
        max_step = float(speed_rad_s) * self.world.get_physics_dt()
        command = previous + np.clip(target - previous, -max_step, max_step)
        self.robot.set_dof_position_targets(command, dof_indices=indices)

    def goto(self, pos, quat, *, cart_speed: float = None) -> str:
        """TCP의 월드 위치와 자세를 한 프레임씩 목표에 맞춘다."""
        if not self._ready():
            return 'fail'

        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        if (pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all()
                or not np.isfinite(quat).all() or np.linalg.norm(quat) < 1e-9):
            return 'fail'
        quat = quat / np.linalg.norm(quat)
        tcp = world_pose(self.robot_cfg['tcp_prim'])
        base = world_pose(self.base)
        if tcp is None or base is None:
            return 'fail'
        angle = 2 * np.arccos(np.clip(abs(np.dot(tcp[1], quat)), 0, 1))
        if np.linalg.norm(tcp[0] - pos) < 0.005 and angle < np.deg2rad(3):
            return 'done'

        # Lula는 tool0까지 모델링한다. 목표 TCP에서 고정 오프셋을 역으로 적용한다.
        tool_quat = q_mul(quat, q_inv(self.tcp_rotation))
        tool_pos = pos - q_rot(tool_quat, self.tcp_offset)
        self.ik.set_robot_base_pose(*base)
        rel_in_base = q_rot(q_inv(base[1]), pos - base[0])
        is_rear = rel_in_base[0] < -0.05
        app_world = q_rot(quat, np.array([0.0, 0.0, 1.0]))
        is_side = abs(float(app_world[2])) < 0.55

        front_seed = _SUCTION_FRONT_SEED if self.robot_cfg.get('hardware') == 'suction' else _GRASP_SEED
        if is_side:
            branch_seed = _SIDE_REAR_SEED if is_rear else _SIDE_FRONT_SEED
        else:
            branch_seed = _REAR_TRAY_SEED if is_rear else front_seed
        current_q = self._positions(self.arm)
        key = (tuple(np.round(pos, 3)), tuple(np.round(quat, 3)))
        seeds = []
        if self._ik_prev is not None and self._ik_key == key:
            seeds.append(self._ik_prev)
        seeds.extend([current_q, branch_seed])
        if is_side:
            for w3_deg in (-90.0, 90.0, 180.0):
                sd_alt = branch_seed.copy()
                sd_alt[5] = np.deg2rad(w3_deg)
                seeds.append(sd_alt)

        target, ok = None, False
        for sd in seeds:
            sol, success = self.ik.compute_inverse_kinematics(
                'tool0', tool_pos, tool_quat, warm_start=sd,
                position_tolerance=0.003, orientation_tolerance=0.03,
            )
            if success and self._within_limits(self.arm, sol):
                w2_pref = (
                    float(np.sin(sol[4])) < -0.15
                    if (self.robot_cfg.get('hardware') == 'suction' and not is_rear)
                    else float(np.sin(sol[4])) > 0.15
                )
                if is_side or w2_pref or target is None:
                    target, ok = np.asarray(sol, dtype=float), True
                    if is_side or w2_pref:
                        break
        if not ok:
            return 'fail'
        self._ik_prev = target
        self._ik_key = key
        self._command(self.arm, target)
        return 'running'

    def track(self, pos, quat) -> str:
        """사전 보간된 60Hz 목표 궤적의 매 프레임 자세를 직접 추종한다."""
        return self.goto(pos, quat)

    def hold_current(self):
        """접촉 정지 시 현재 관절 각도를 그대로 유지한다."""
        if not self._ready():
            return
        cur = self._positions(self.arm).astype(float).copy()
        self.robot.set_dof_position_targets(cur, dof_indices=self.arm)

    def solve_ik(self, pos, quat) -> np.ndarray | None:
        """주어진 월드 TCP 목표(pos, quat)에 대해 현재 관절 자세를 우선 시드로 유효 IK 해를 반환한다."""
        if not self._ready():
            return None
        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        if pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all() or not np.isfinite(quat).all():
            return None
        quat = quat / max(1e-9, float(np.linalg.norm(quat)))
        base = world_pose(self.base)
        if base is None:
            return None
        tool_quat = q_mul(quat, q_inv(self.tcp_rotation))
        tool_pos = pos - q_rot(tool_quat, self.tcp_offset)
        self.ik.set_robot_base_pose(*base)
        rel_in_base = q_rot(q_inv(base[1]), pos - base[0])
        is_rear = rel_in_base[0] < -0.18
        app_world = q_rot(quat, np.array([0.0, 0.0, 1.0]))
        is_side = abs(float(app_world[2])) < 0.55
        front_seed = _SUCTION_FRONT_SEED if self.robot_cfg.get('hardware') == 'suction' else _GRASP_SEED
        seed0 = (_SIDE_REAR_SEED if is_rear else _SIDE_FRONT_SEED) if is_side else (_REAR_TRAY_SEED if is_rear else front_seed)
        cur_q = np.asarray(self._positions(self.arm), dtype=float)
        seeds = [cur_q]
        for w3_deg in (0.0, -45.0, 45.0, -90.0, 90.0, 180.0):
            sd = seed0.copy()
            sd[5] = np.deg2rad(w3_deg)
            seeds.append(sd)
        if -0.25 <= rel_in_base[0] <= 0.05:
            alt0 = _SIDE_FRONT_SEED if is_side else _GRASP_SEED
            seeds.append(alt0.copy())
        arm_lim = self.limits[self.arm]
        for sd in seeds:
            sol, ok = self.ik.compute_inverse_kinematics(
                'tool0', tool_pos, tool_quat, warm_start=sd,
                position_tolerance=0.003, orientation_tolerance=0.03,
            )
            if not ok:
                continue
            sol_u = np.asarray(sol, dtype=float).copy()
            for i in range(len(sol_u)):
                best = sol_u[i]
                best_d = abs(best - cur_q[i])
                for k in (-2, -1, 1, 2):
                    cand = sol_u[i] + k * (2.0 * np.pi)
                    if arm_lim[i, 0] <= cand <= arm_lim[i, 1] and abs(cand - cur_q[i]) < best_d:
                        best = cand
                        best_d = abs(cand - cur_q[i])
                sol_u[i] = best
            if self._within_limits(self.arm, sol_u):
                return sol_u
        return None

    def can_reach(self, pos, quat) -> bool:
        """주어진 월드 TCP 목표(pos, quat)에 대해 유효 관절 한계 내 IK 해가 존재하는지 사전 검사한다."""
        return self.solve_ik(pos, quat) is not None

    def _within_limits(self, indices, target):
        limits = self.limits[indices]
        return np.all(target >= limits[:, 0]) and np.all(target <= limits[:, 1])

    def gripper(self, close: bool) -> str:
        """2F-140의 주 구동 관절을 열거나 닫는다. physics 모드에서는 물체 접촉 정지(stall) + 탄성 예압을 감지한다."""
        if not self._ready():
            return 'fail'
        target = self.closed if close else self.opened
        if not self._within_limits(self.finger, target):
            return 'fail'
        current = float(self._positions(self.finger)[0])
        if not close:
            self._gripping = False
            self._close_ticks = 0
            self._stall_ticks = 0
            self._finger_hist.clear()
            if abs(current - float(target[0])) < np.deg2rad(2.5):
                self.robot.set_dof_position_targets(target, dof_indices=self.finger)
                return 'done'
            self._command(self.finger, target, speed_rad_s=1.6)
            return 'running'

        # 테이퍼 고무패드 장착 시 양 패드 자기접촉(≈0.648 rad) 전인 0.622 rad 를 물리 닫힘 상한으로 제한해 과압착 수박씨 이탈을 방지한다.
        phys_cap_rad = min(float(self.close_threshold), 0.644) if not self.attach else float(self.close_threshold)
        cap_ratio = (phys_cap_rad - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
        capped_target = self.opened + cap_ratio * (self.closed - self.opened)

        dt_call = float((self.world.get_rendering_dt() if self._live_timing else self.world.get_physics_dt()) or (1.0 / 60.0))
        hist_win = max(4, int(round(0.065 / dt_call)))
        min_close_n = max(5, int(round(0.085 / dt_call)))
        stall_need = max(2, int(round(0.035 / dt_call)))

        self._close_ticks += 1
        self._finger_hist.append(current)
        while len(self._finger_hist) > hist_win:
            self._finger_hist.pop(0)

        remaining = phys_cap_rad - current
        if remaining < np.deg2rad(1.2):
            self.robot.set_dof_position_targets(capped_target, dof_indices=self.finger)
            self._gripping = True
            self._close_ticks = 0
            self._stall_ticks = 0
            self._finger_hist.clear()
            return 'done'

        # 호출 주기(렌더 또는 물리 dt)에 무관한 물리 시간(≈0.065s) 변위 창으로 접촉 정지각(stall)을 검출하고 예압으로 잠근다 (2mm 평면 패드 + 110mm 공구상자 지원).
        if (not self.attach and self._close_ticks >= min_close_n and len(self._finger_hist) >= hist_win
                and current > float(self.opened[0]) + 0.025):
            window_delta = abs(current - self._finger_hist[0])
            if window_delta < 0.0040:
                self._stall_ticks += 1
            else:
                self._stall_ticks = 0
            if self._stall_ticks >= stall_need:
                preload = min(phys_cap_rad, current + 0.028)
                ratio = (preload - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
                hold = self.opened + ratio * (self.closed - self.opened)
                self.robot.set_dof_position_targets(hold, dof_indices=self.finger)
                self._gripping = True
                self._close_ticks = 0
                self._stall_ticks = 0
                self._finger_hist.clear()
                return 'done'

        self._command(self.finger, capped_target, speed_rad_s=1.0)
        return 'running'

    def goto_joints(self, target_q) -> str:
        """관절 공간 목표 각도(6축 rad)로 부드럽게 이동한다."""
        if not self._ready():
            return 'fail'
        q = np.asarray(target_q, dtype=float)
        if q.shape != (6,) or not self._within_limits(self.arm, q):
            return 'fail'
        current = self._positions(self.arm)
        self._command(self.arm, q)
        return 'done' if np.max(np.abs(q - current)) < np.deg2rad(2.0) else 'running'

    def home(self) -> str:
        """팔의 여섯 관절을 주행용 접은 자세로 복귀시킨다."""
        if not self._ready() or not self._within_limits(self.arm, _HOME):
            return 'fail'
        current = self._positions(self.arm)
        self._command(self.arm, _HOME)
        return 'done' if np.max(np.abs(_HOME - current)) < np.deg2rad(2) else 'running'


def _min_jerk(u: float) -> float:
    u = float(np.clip(u, 0.0, 1.0))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _slerp(q0: np.ndarray, q1: np.ndarray, s: float) -> np.ndarray:
    q0 = np.asarray(q0, dtype=float) / max(1e-9, float(np.linalg.norm(q0)))
    q1 = np.asarray(q1, dtype=float) / max(1e-9, float(np.linalg.norm(q1)))
    d = float(np.dot(q0, q1))
    if d < 0.0:
        q1 = -q1
        d = -d
    if d > 0.9995:
        out = q0 + s * (q1 - q0)
        return out / np.linalg.norm(out)
    th0 = np.arccos(np.clip(d, -1.0, 1.0))
    th = th0 * float(s)
    v = q1 - q0 * d
    v /= max(1e-9, float(np.linalg.norm(v)))
    return q0 * np.cos(th) + v * np.sin(th)


def _mat_to_quat(m: np.ndarray) -> np.ndarray:
    m = np.asarray(m, dtype=float)
    tr = float(m[0, 0] + m[1, 1] + m[2, 2])
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    arr = np.asarray(q, dtype=float)
    return arr / np.linalg.norm(arr)


class SmoothArmMotion(ArmMotion):
    """PR #35 · PR #40 검증 완료된 240 Hz 물리 스텝 선형 보간 + min-jerk + 국소 Newton IK 무떨림 팔 제어기."""

    def __init__(
        self,
        world,
        robot_cfg,
        cfg,
        empty_cart_speed: float = None,
        carry_cart_speed: float = None,
        ang_speed: float = None,
        empty_joint_speed: float = None,
        carry_joint_speed: float = None,
    ):
        super().__init__(world, robot_cfg, cfg)
        m_doc = (cfg.get('motion') if isinstance(cfg, dict) else None)
        if not m_doc:
            try:
                from shop_config import load_motion
                m_doc = load_motion()
            except Exception:  # noqa: BLE001
                m_doc = {}
        arm_m = (m_doc or {}).get('arm') or {}
        scale = float(arm_m.get('speed_scale', 1.0))
        self.speed_scale = scale
        self.empty_cart_speed = float(empty_cart_speed) if empty_cart_speed is not None else float(arm_m.get('empty_cart_speed_mps', 0.45)) * scale
        self.carry_cart_speed = float(carry_cart_speed) if carry_cart_speed is not None else float(arm_m.get('carry_cart_speed_mps', 0.20)) * scale
        self.touchdown_cart_speed = float(arm_m.get('touchdown_cart_speed_mps', 0.08))
        self.ang_speed = float(ang_speed) if ang_speed is not None else float(arm_m.get('ang_speed_rad_s', 1.05)) * scale
        self.empty_joint_speed = float(empty_joint_speed) if empty_joint_speed is not None else float(arm_m.get('empty_joint_speed_rad_s', 1.30)) * scale
        self.carry_joint_speed = float(carry_joint_speed) if carry_joint_speed is not None else float(arm_m.get('carry_joint_speed_rad_s', 0.45)) * scale
        self.orbit_joint_speed = float(arm_m.get('orbit_joint_speed_rad_s', 0.95)) * scale
        self.phys_t = 0.0
        self._seg = None
        self._interp = None
        self._q_cmd = None
        self._finger_interp = None
        self._finger_cmd = None
        self.grip_hold = None
        self._squeeze_ticks = 0
        self.coop_paused = False

    def attach_physics(self, world):
        cb_name = f'smooth_arm_{self.robot_cfg.get("name", "robot")}'
        world.add_physics_callback(cb_name, self._on_physics)

    def reset_interpolation(self):
        self._seg = None
        self._interp = None
        self._q_cmd = None
        self._finger_interp = None
        self._finger_cmd = None

    def _on_physics(self, step):
        self.phys_t += float(step)
        if self.robot is None or self.coop_paused:
            return
        try:
            if self._interp is not None:
                t0, t1, qa, qb = self._interp
                a = 1.0 if t1 <= t0 else min(max((self.phys_t - t0) / (t1 - t0), 0.0), 1.0)
                q = qa + a * (qb - qa)
                self.robot.set_dof_position_targets(q, dof_indices=self.arm)
                self._q_cmd = q
            if self._finger_interp is not None:
                t0, t1, fa, fb = self._finger_interp
                a = 1.0 if t1 <= t0 else min(max((self.phys_t - t0) / (t1 - t0), 0.0), 1.0)
                self._finger_cmd = fa + a * (fb - fa)
                self.robot.set_dof_position_targets(self._finger_cmd, dof_indices=self.finger)
        except Exception as exc:  # noqa: BLE001
            print(f'[smooth_arm] physics callback 오류: {exc}', flush=True)

    def _lookahead(self) -> float:
        return float(self.world.get_rendering_dt() or self.world.get_physics_dt())

    def _current_cmd(self) -> np.ndarray:
        if self._q_cmd is None:
            self._q_cmd = self._positions(self.arm).astype(float).copy()
        return self._q_cmd

    def _plan_to(self, q_next: np.ndarray):
        cur = self._current_cmd().copy()
        la = self._lookahead()
        lim = 1.5 * la
        q_next = cur + np.clip(np.asarray(q_next, dtype=float) - cur, -lim, lim)
        self._interp = (self.phys_t, self.phys_t + la, cur, q_next)

    def _tcp_from_q(self, q: np.ndarray):
        p, r = self.ik.compute_forward_kinematics('tool0', np.asarray(q, dtype=float))
        tool_q = _mat_to_quat(r)
        return np.asarray(p, dtype=float) + q_rot(tool_q, self.tcp_offset), q_mul(tool_q, self.tcp_rotation)

    def _pose_error(self, q: np.ndarray, p_des: np.ndarray, r_des: np.ndarray):
        p, r = self._tcp_from_q(q)
        qe = q_mul(r_des, q_inv(r))
        if qe[0] < 0.0:
            qe = -qe
        return np.concatenate([p_des - p, 2.0 * qe[1:]]), p, r

    def _unwrap_near(self, sol: np.ndarray, ref: np.ndarray) -> np.ndarray:
        out = np.asarray(sol, dtype=float).copy()
        arm_lim = self.limits[self.arm]
        for i in range(len(out)):
            best = out[i]
            best_d = abs(best - ref[i])
            for k in (-2, -1, 1, 2):
                cand = out[i] + k * (2.0 * np.pi)
                if arm_lim[i, 0] <= cand <= arm_lim[i, 1] and abs(cand - ref[i]) < best_d:
                    best = cand
                    best_d = abs(cand - ref[i])
            out[i] = best
        return out

    def _solve_local(self, q: np.ndarray, p_des: np.ndarray, r_des: np.ndarray, iters: int = 15, lam: float = 0.01):
        q = np.array(q, dtype=float)
        for _ in range(iters):
            e, p0, r0 = self._pose_error(q, p_des, r_des)
            if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) < 1e-5:
                break
            J = np.zeros((6, len(q)))
            eps = 1e-6
            for i in range(len(q)):
                qi = q.copy()
                qi[i] += eps
                p, r = self._tcp_from_q(qi)
                dr = q_mul(r, q_inv(r0))
                if dr[0] < 0.0:
                    dr = -dr
                J[:3, i] = (p - p0) / eps
                J[3:, i] = 2.0 * dr[1:] / eps
            q = q + J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
        e, _, _ = self._pose_error(q, p_des, r_des)
        return q, (float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])))

    def goto(self, pos, quat, *, cart_speed: float = None) -> str:
        if not self._ready():
            return 'fail'
        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        if (pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all()
                or not np.isfinite(quat).all() or np.linalg.norm(quat) < 1e-9):
            return 'fail'
        quat = quat / np.linalg.norm(quat)
        tcp = world_pose(self.robot_cfg['tcp_prim'])
        base = world_pose(self.base)
        if tcp is None or base is None:
            return 'fail'

        spd_key = None if cart_speed is None else round(float(cart_speed), 4)
        key = ('cart', tuple(np.round(pos, 4)), tuple(np.round(quat, 4)), spd_key)
        if self._seg is None or self._seg['key'] != key:
            self._seg_base = (np.array(base[0], dtype=float), np.array(base[1], dtype=float))
            self.ik.set_robot_base_pose(*self._seg_base)
            q0 = self._current_cmd().copy()
            p0, r0 = self._tcp_from_q(q0)
            dist = float(np.linalg.norm(pos - p0))
            ang = 2.0 * np.arccos(np.clip(abs(float(np.dot(r0, quat))), 0.0, 1.0))
            c_spd = float(cart_speed) if cart_speed is not None else (
                self.carry_cart_speed if (self._gripping and not self.attach) else self.empty_cart_speed
            )
            a_spd = min(self.ang_speed, 2.2 * c_spd) if (self._gripping and not self.attach) else self.ang_speed
            T = max(0.60, 1.875 * dist / max(0.03, c_spd), 1.875 * ang / max(0.1, a_spd))
            self._seg = {'kind': 'cart', 'key': key, 't0': self.phys_t, 'T': T, 'p0': p0, 'r0': r0, 'p1': pos, 'r1': quat}
            self._ik_prev = q0.copy()

        sg = self._seg
        self.ik.set_robot_base_pose(*self._seg_base)
        s = _min_jerk((self.phys_t + self._lookahead() - sg['t0']) / sg['T'])
        p = sg['p0'] + s * (sg['p1'] - sg['p0'])
        r = _slerp(sg['r0'], sg['r1'], s)

        target, res = self._solve_local(self._ik_prev, p, r)
        if res[0] > 0.0015 or res[1] > 0.015 or not self._within_limits(self.arm, target):
            # 60Hz 스텝에서 스텝당 이동량이 커질 때 전역 Lula 분기 점프(손목 180° 뒤집힘) 전에 감쇠 국소 IK 우선 시도
            target, res = self._solve_local(self._ik_prev, p, r, iters=60, lam=0.08)
        if res[0] > 0.0015 or res[1] > 0.015 or not self._within_limits(self.arm, target):
            tool_quat = q_mul(r, q_inv(self.tcp_rotation))
            tool_pos = p - q_rot(tool_quat, self.tcp_offset)
            rel_in_base = q_rot(q_inv(self._seg_base[1]), p - self._seg_base[0])
            is_rear = rel_in_base[0] < -0.05
            app_world = q_rot(r, np.array([0.0, 0.0, 1.0]))
            is_side = abs(float(app_world[2])) < 0.55
            front_seed = _SUCTION_FRONT_SEED if self.robot_cfg.get('hardware') == 'suction' else _GRASP_SEED
            branch_seed = (_SIDE_REAR_SEED if is_rear else _SIDE_FRONT_SEED) if is_side else (_REAR_TRAY_SEED if is_rear else front_seed)
            holding_phys = bool(self._gripping and not self.attach)
            seeds = (self._ik_prev,) if holding_phys else (self._ik_prev, branch_seed)
            ok_ik = False
            for sd in seeds:
                sol, success = self.ik.compute_inverse_kinematics(
                    'tool0', tool_pos, tool_quat, warm_start=sd,
                    position_tolerance=0.002, orientation_tolerance=0.02,
                )
                if not success:
                    continue
                sol_u = self._unwrap_near(np.asarray(sol, dtype=float), self._ik_prev)
                if not self._within_limits(self.arm, sol_u):
                    continue
                if holding_phys and float(np.max(np.abs(sol_u - self._ik_prev))) > np.deg2rad(45.0):
                    continue
                target = sol_u
                ok_ik = True
                break
            if not ok_ik:
                return 'fail'

        self._ik_prev = np.asarray(target, dtype=float)
        self._plan_to(self._ik_prev)
        angle = 2.0 * np.arccos(np.clip(abs(float(np.dot(tcp[1], quat))), 0.0, 1.0))
        dt_seg = self.phys_t - sg['t0']
        pos_err = float(np.linalg.norm(tcp[0] - pos))
        arrived = (pos_err < 0.008 and angle < np.deg2rad(3.5)) or (
            dt_seg >= sg['T'] + 0.40 and pos_err < 0.022 and angle < np.deg2rad(7.0)
        )
        return 'done' if (dt_seg >= sg['T'] and arrived) else 'running'

    def hold_current(self):
        if not self._ready():
            return
        self._seg = None
        self._interp = None
        cur = self._positions(self.arm).astype(float).copy()
        self._q_cmd = cur
        self._ik_prev = cur.copy()
        self.robot.set_dof_position_targets(cur, dof_indices=self.arm)

    def track(self, pos, quat) -> str:
        """_timed_path 및 StockRetreat 처럼 외부에서 이미 매 스텝 min-jerk 보간한 TCP 목표를 지연 없이 추종한다."""
        if not self._ready():
            return 'fail'
        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        if (pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all()
                or not np.isfinite(quat).all() or np.linalg.norm(quat) < 1e-9):
            return 'fail'
        quat = quat / np.linalg.norm(quat)
        tcp = world_pose(self.robot_cfg['tcp_prim'])
        base = world_pose(self.base)
        if tcp is None or base is None:
            return 'fail'

        self._seg = None
        self._interp = None
        self.ik.set_robot_base_pose(*base)
        q_ref = self._q_cmd.copy() if self._q_cmd is not None else self._positions(self.arm).astype(float).copy()

        target, res = self._solve_local(q_ref, pos, quat)
        if res[0] > 0.0015 or res[1] > 0.015 or not self._within_limits(self.arm, target):
            target, res = self._solve_local(q_ref, pos, quat, iters=60, lam=0.08)
        if res[0] > 0.002 or res[1] > 0.02 or not self._within_limits(self.arm, target):
            tool_quat = q_mul(quat, q_inv(self.tcp_rotation))
            tool_pos = pos - q_rot(tool_quat, self.tcp_offset)
            sol, success = self.ik.compute_inverse_kinematics(
                'tool0', tool_pos, tool_quat, warm_start=q_ref,
                position_tolerance=0.002, orientation_tolerance=0.02,
            )
            if not success:
                return 'fail'
            sol_u = self._unwrap_near(np.asarray(sol, dtype=float), q_ref)
            if not self._within_limits(self.arm, sol_u) or float(np.max(np.abs(sol_u - q_ref))) > np.deg2rad(25.0):
                return 'fail'
            target = sol_u

        dt_phys = float(self.world.get_physics_dt() or (1.0 / 60.0))
        max_step = 2.2 * dt_phys
        cmd = q_ref + np.clip(np.asarray(target, dtype=float) - q_ref, -max_step, max_step)
        self._q_cmd = cmd
        self._ik_prev = cmd.copy()
        self.robot.set_dof_position_targets(cmd, dof_indices=self.arm)

        angle = 2.0 * np.arccos(np.clip(abs(float(np.dot(tcp[1], quat))), 0.0, 1.0))
        pos_err = float(np.linalg.norm(tcp[0] - pos))
        return 'done' if (pos_err < 0.006 and angle < np.deg2rad(3.5)) else 'running'

    def goto_joints(self, target_q) -> str:
        if not self._ready():
            return 'fail'
        qt = np.asarray(target_q, dtype=float)
        if qt.shape != (6,) or not self._within_limits(self.arm, qt):
            return 'fail'
        key = ('joint', tuple(np.round(qt, 4)))
        if self._seg is None or self._seg['key'] != key:
            q0 = self._current_cmd().copy()
            j_spd = self.carry_joint_speed if (self._gripping and not self.attach) else self.empty_joint_speed
            T = max(0.60, 1.875 * float(np.max(np.abs(qt - q0))) / max(0.1, j_spd))
            self._seg = {'kind': 'joint', 'key': key, 't0': self.phys_t, 'T': T, 'q0': q0}
        sg = self._seg
        s = _min_jerk((self.phys_t + self._lookahead() - sg['t0']) / sg['T'])
        q_des = sg['q0'] + s * (qt - sg['q0'])
        self._plan_to(q_des)
        self._ik_prev = q_des.copy()
        cur = self._positions(self.arm)
        dt_j = self.phys_t - sg['t0']
        j_err = float(np.max(np.abs(qt - cur)))
        j_arrived = j_err < np.deg2rad(2.2) or (dt_j >= sg['T'] + 0.35 and j_err < np.deg2rad(4.2))
        return 'done' if (dt_j >= sg['T'] and j_arrived) else 'running'

    def home(self) -> str:
        return self.goto_joints(_HOME)

    def _finger_direct(self, target: np.ndarray):
        self._finger_interp = None
        self._finger_cmd = np.asarray(target, dtype=float)
        self.robot.set_dof_position_targets(self._finger_cmd, dof_indices=self.finger)

    def tighten_grip(self, extra_rad: float = 0.012):
        """운반 중 미세 미끄러짐(slip) 감지 시 PR #35/PR #40 반사(reflex)와 동일하게 예압각을 즉시 보강한다."""
        if not self._ready() or self.attach or not self._gripping:
            return
        phys_cap_rad = min(float(self.close_threshold), 0.644)
        cur_hold = float(self.grip_hold) if self.grip_hold is not None else float(self._positions(self.finger)[0])
        new_hold = min(phys_cap_rad, cur_hold + float(extra_rad))
        self.grip_hold = new_hold
        ratio = (new_hold - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
        self._finger_direct(self.opened + ratio * (self.closed - self.opened))

    def gripper(self, close: bool) -> str:
        if not self._ready():
            return 'fail'
        if not close:
            self.grip_hold = None
            self._squeeze_ticks = 0
        if close and self.grip_hold is not None:
            ratio = (float(self.grip_hold) - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
            self._finger_direct(self.opened + ratio * (self.closed - self.opened))
            if self._squeeze_ticks > 0:
                self._squeeze_ticks -= 1
                return 'running'
            return 'done'

        prev_grip = self._gripping
        # 실제 렌더 주기를 기준으로 물리 콜백에서 보간
        target = self.closed if close else self.opened
        if not self._within_limits(self.finger, target):
            return 'fail'
        current = float(self._positions(self.finger)[0])
        la = self._lookahead()

        if not close:
            self._gripping = False
            self._close_ticks = 0
            self._stall_ticks = 0
            self._finger_hist.clear()
            if abs(current - float(target[0])) < np.deg2rad(2.5):
                self._finger_direct(target)
                return 'done'
            prev = self._finger_cmd if self._finger_cmd is not None else self.robot.get_dof_position_targets(dof_indices=self.finger).numpy()[0].astype(float)
            step = 1.8 * la
            cmd = prev + np.clip(np.asarray(target, dtype=float) - prev, -step, step)
            self._finger_interp = (self.phys_t, self.phys_t + la, prev, cmd)
            return 'running'

        phys_cap_rad = min(float(self.close_threshold), 0.643) if not self.attach else float(self.close_threshold)
        cap_ratio = (phys_cap_rad - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
        capped_target = self.opened + cap_ratio * (self.closed - self.opened)

        dt_call = float((self.world.get_rendering_dt() if self._live_timing else self.world.get_physics_dt()) or (1.0 / 60.0))
        hist_win = max(4, int(round(0.065 / dt_call)))
        min_close_n = max(5, int(round(0.080 / dt_call)))
        stall_need = max(2, int(round(0.035 / dt_call)))
        sqz_ticks = max(4, int(round(0.065 / dt_call)))

        self._close_ticks += 1
        self._finger_hist.append(current)
        while len(self._finger_hist) > hist_win:
            self._finger_hist.pop(0)

        remaining = phys_cap_rad - current
        if remaining < np.deg2rad(1.0):
            self.grip_hold = phys_cap_rad
            self._squeeze_ticks = sqz_ticks
            self._finger_direct(capped_target)
            self._gripping = True
            self._close_ticks = 0
            self._stall_ticks = 0
            self._finger_hist.clear()
            return 'running'

        if (not self.attach and self._close_ticks >= min_close_n and len(self._finger_hist) >= hist_win
                and current > float(self.opened[0]) + 0.025):
            if abs(current - self._finger_hist[0]) < 0.0045:
                self._stall_ticks += 1
            else:
                self._stall_ticks = 0
            if self._stall_ticks >= stall_need:
                preload = min(phys_cap_rad, current + 0.035)
                self.grip_hold = preload
                self._squeeze_ticks = sqz_ticks
                ratio = (preload - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
                self._finger_direct(self.opened + ratio * (self.closed - self.opened))
                self._gripping = True
                self._close_ticks = 0
                self._stall_ticks = 0
                self._finger_hist.clear()
                return 'running'

        prev = self._finger_cmd if self._finger_cmd is not None else self.robot.get_dof_position_targets(dof_indices=self.finger).numpy()[0].astype(float)
        step = 1.15 * la
        cmd = prev + np.clip(capped_target - prev, -step, step)
        self._finger_interp = (self.phys_t, self.phys_t + la, prev, cmd)
        self._gripping = prev_grip
        return 'running'
