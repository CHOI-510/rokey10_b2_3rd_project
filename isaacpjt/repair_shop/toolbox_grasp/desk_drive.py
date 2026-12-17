"""책상 앞 이동 구동기: 메카넘 4륜 속도를 직접 주는 단순 구동 (틱 단위, 비차단).

용도: 공구상자 A 를 놓은 뒤 B 를 놓을 책상 위치로 가는 짧은 이동 (같은 책상 앞 평행 이동).
Nav2 를 쓰지 않는다. `ArmTask` 같은 틱 기반 상태머신에서 매 틱 `step()` 을 부르면 된다.
트레이 앞 → 책상 앞 같은 장거리 운송은 대상이 아니다 (Nav2 몫).

사용 (ArmTask 안)
    drive = MecanumDeskDrive(robot, base_pose_fn, goal_xy, goal_yaw)
    ...매 틱: r = drive.step(sim_time)   # 'running' | 'done' | 'fail'
    끝나거나 취소되면 drive.stop()
"""
import math

import numpy as np

from coop.leader_follower_ctrl import RIDGEBACK_WHEEL_NAMES, MecanumFormationDriver


class MecanumDeskDrive:
    def __init__(self, robot, base_pose_fn, goal_xy, goal_yaw, v_max=0.25, w_max=0.35, pos_tol_m=0.03, timeout_s=90.0):
        """robot: 바퀴 관절을 가진 Articulation(motion.robot) · base_pose_fn() -> (xy ndarray, heading rad)."""
        self.robot = robot
        self.base_pose_fn = base_pose_fn
        names = list(robot.dof_names)
        self.wheels = np.array([names.index(w) for w in RIDGEBACK_WHEEL_NAMES], np.int32)
        self.driver = MecanumFormationDriver(goal_xy, goal_yaw, v_max=v_max, w_max=w_max, pos_tol_m=pos_tol_m)
        self.timeout_s = float(timeout_s)
        self.t0 = None
        self.dist = float('nan')
        self.dyaw = float('nan')

    def step(self, sim_time):
        if self.t0 is None:
            self.t0 = float(sim_time)
        xy, heading = self.base_pose_fn()
        rates, arrived, self.dist, self.dyaw = self.driver.compute(np.asarray(xy, float), float(heading))
        if arrived:
            self.stop()
            return 'done'
        if float(sim_time) - self.t0 > self.timeout_s:
            self.stop()
            return 'fail'
        self.robot.set_dof_velocity_targets(rates, dof_indices=self.wheels)
        return 'running'

    def stop(self):
        self.robot.set_dof_velocity_targets(np.zeros(len(self.wheels)), dof_indices=self.wheels)
