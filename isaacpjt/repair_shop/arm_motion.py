"""Isaac Sim의 UR10e와 2F-140을 한 프레임씩 제어한다."""

import numpy as np

from arm_link import q_inv, q_mul, q_rot, world_pose

# 전방 공구 테이블(0.80m) 및 후방 베이스 트레이(z≈0.31m) 모두 동일한 손목 분기(shoulder_lift+elbow+wrist_1=+90°, wrist_2=+90°)를 유지한다.
_GRASP_SEED = np.deg2rad([22, -65, 68, 87, 90, -22])
_REAR_TRAY_SEED = np.deg2rad([160, -65, 95, 60, 90, 0])
_HOME = np.deg2rad([0, -95, 130, 55, 90, 0])


class ArmMotion:
    def __init__(self, world, robot_cfg, cfg):
        self.world = world
        self.robot_cfg = robot_cfg
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.robot = None
        self._close_ticks = 0
        self._stall_ticks = 0
        self._finger_hist = []
        self._gripping = False
        self._ik_prev = None
        self._ik_key = None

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
        config = interface_config_loader.load_supported_motion_policy_config('UR10e', 'RMPflow')
        self.ik = LulaKinematicsSolver(config['robot_description_path'], config['urdf_path'])
        prefix = 'ur_' if 'ur_shoulder_pan_joint' in robot.dof_names else ''
        self.arm = np.array([robot.dof_names.index(prefix + name)
                             for name in self.ik.get_joint_names()], dtype=np.int32)
        lower, upper = robot.get_dof_limits()
        self.limits = np.column_stack((lower.numpy()[0], upper.numpy()[0]))

        finger_name = 'gripper_finger_joint'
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

    def goto(self, pos, quat) -> str:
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
        branch_seed = _REAR_TRAY_SEED if rel_in_base[0] < -0.05 else _GRASP_SEED
        current_q = self._positions(self.arm)
        key = (tuple(np.round(pos, 3)), tuple(np.round(quat, 3)))
        seeds = []
        if self._ik_prev is not None and self._ik_key == key:
            seeds.append(self._ik_prev)
        seeds.extend([current_q, branch_seed])

        target, ok = None, False
        for sd in seeds:
            sol, success = self.ik.compute_inverse_kinematics(
                'tool0', tool_pos, tool_quat, warm_start=sd,
                position_tolerance=0.003, orientation_tolerance=0.03,
            )
            if success and self._within_limits(self.arm, sol):
                # wrist_2(+90° 분기) 반전 방지: 가능하면 sin(wrist_2) > 0 해를 우선 선택
                if float(np.sin(sol[4])) > 0.15 or target is None:
                    target, ok = np.asarray(sol, dtype=float), True
                    if float(np.sin(sol[4])) > 0.15:
                        break
        if not ok:
            return 'fail'
        self._ik_prev = target
        self._ik_key = key
        self._command(self.arm, target)
        return 'running'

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
        phys_cap_rad = min(float(self.close_threshold), 0.622) if not self.attach else float(self.close_threshold)
        cap_ratio = (phys_cap_rad - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
        capped_target = self.opened + cap_ratio * (self.closed - self.opened)

        self._close_ticks += 1
        self._finger_hist.append(current)
        if len(self._finger_hist) > 14:
            self._finger_hist.pop(0)

        remaining = phys_cap_rad - current
        if remaining < np.deg2rad(1.2):
            self.robot.set_dof_position_targets(capped_target, dof_indices=self.finger)
            self._gripping = True
            self._close_ticks = 0
            self._stall_ticks = 0
            self._finger_hist.clear()
            return 'done'

        # 14스텝(≈0.06s) 변위 창으로 물체 접촉 정지각(stall)을 검출하고 +0.028 rad 탄성 예압으로 잠근다.
        if (not self.attach and self._close_ticks > 20 and len(self._finger_hist) == 14
                and current > float(self.opened[0]) + 0.08):
            window_delta = abs(current - self._finger_hist[0])
            if window_delta < 0.0035:
                self._stall_ticks += 1
            else:
                self._stall_ticks = 0
            if self._stall_ticks >= 8:
                preload = min(phys_cap_rad, current + 0.024)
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
