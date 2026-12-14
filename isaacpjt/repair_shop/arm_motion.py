"""Isaac Sim의 UR10e와 2F-140을 한 프레임씩 제어한다."""

import numpy as np

from arm_link import q_inv, q_mul, q_rot, world_pose

# 렌치 파지 연습과 같은 양의 엘보 자세를 IK의 초기값으로 사용한다.
_GRASP_SEED = np.deg2rad([22, -33, 85, 38, 90, -22])
_HOME = np.deg2rad([0, -95, 130, 55, 90, 0])


class ArmMotion:
    def __init__(self, world, robot_cfg, cfg):
        self.world = world
        self.robot_cfg = robot_cfg
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.robot = None
        self._close_ticks = 0
        self._stall_ticks = 0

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

    def _command(self, indices, target):
        previous = self.robot.get_dof_position_targets(dof_indices=indices).numpy()[0]
        max_step = 1.5 * self.world.get_physics_dt()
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
        if np.linalg.norm(tcp[0] - pos) < 0.01 and angle < np.deg2rad(3):
            return 'done'

        # Lula는 tool0까지 모델링한다. 목표 TCP에서 고정 오프셋을 역으로 적용한다.
        tool_quat = q_mul(quat, q_inv(self.tcp_rotation))
        tool_pos = pos - q_rot(tool_quat, self.tcp_offset)
        self.ik.set_robot_base_pose(*base)
        target, success = self.ik.compute_inverse_kinematics(
            'tool0', tool_pos, tool_quat, warm_start=_GRASP_SEED,
            position_tolerance=0.001, orientation_tolerance=0.01,
        )
        if not success or not self._within_limits(self.arm, target):
            return 'fail'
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
            self._close_ticks = 0
            self._stall_ticks = 0
            if current - float(target[0]) < np.deg2rad(1.5):
                self.robot.set_dof_position_targets(target, dof_indices=self.finger)
                return 'done'
            self._command(self.finger, target)
            return 'running'

        self._close_ticks += 1
        remaining = float(self.close_threshold) - current
        if remaining < np.deg2rad(1.5):
            self.robot.set_dof_position_targets(target, dof_indices=self.finger)
            self._close_ticks = 0
            self._stall_ticks = 0
            return 'done'

        if not self.attach and self._close_ticks > 15 and current > float(self.opened[0]) + 0.04:
            vel = float(self.robot.get_dof_velocities(dof_indices=self.finger[:1]).numpy()[0][0])
            if abs(vel) < 0.025:
                self._stall_ticks += 1
            else:
                self._stall_ticks = 0
            if self._stall_ticks >= 12:
                preload = min(float(self.closed[0]), current + 0.045)
                ratio = (preload - float(self.opened[0])) / max(1e-6, float(self.closed[0] - self.opened[0]))
                hold = self.opened + ratio * (self.closed - self.opened)
                self.robot.set_dof_position_targets(hold, dof_indices=self.finger)
                self._close_ticks = 0
                self._stall_ticks = 0
                return 'done'

        self._command(self.finger, target)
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
