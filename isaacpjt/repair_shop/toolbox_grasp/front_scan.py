"""PR #106 waypoint observation pose and J1-fixed IK."""
import math
import numpy as np

from arm_link import _quat_to_rotm, _rotm_to_quat, q_rot, robot_base_path, world_pose, yaw_quat

from shop_config import robot_model

FRONT_HOME = np.deg2rad(robot_model()['home_deg'])


def front_scan_joints(motion, rcfg, cam_path, *, home=FRONT_HOME,
                      view_origin=None, forward=None, camera_position=None, tilt_deg=8.0):
    base_p, base_q = world_pose(robot_base_path(rcfg))
    base_xy = base_p[:2] if view_origin is None else view_origin
    fwd = q_rot(yaw_quat(base_q), np.array([1., 0., 0.]))[:2]
    if forward is not None:
        fwd = np.asarray(forward)
    left = np.array([-fwd[1], fwd[0]])
    cp, cq = world_pose(cam_path)
    tp, tq = world_pose(rcfg['tcp_prim'])
    tool_r = _quat_to_rotm(tq)
    rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
    rel_r = tool_r.T @ _quat_to_rotm(cq)
    # PR #106 웨이포인트 스캔은 광축을 전방에서 8도 아래로 기울인다.
    tilt = math.radians(tilt_deg)
    forward3 = np.append(fwd, 0.)
    up3 = np.array([0., 0., 1.])
    desired_cam = np.column_stack((np.append(-left, 0.), math.sin(tilt) * forward3 + math.cos(tilt) * up3,
                                   -math.cos(tilt) * forward3 + math.sin(tilt) * up3))
    desired_tool = desired_cam @ rel_r.T
    camera_pos = camera_position
    if camera_pos is None:
        camera_pos = np.array([*base_xy, 1.05]) + np.append(fwd * 0.30, 0.)
    front_pos = camera_pos - desired_tool @ rel_p
    front_q = _rotm_to_quat(desired_tool)
    base_pose = world_pose(motion.base)
    motion.ik.set_robot_base_pose(*base_pose)
    # J1은 0으로 고정하고 나머지 다섯 축으로 광축·높이·전방 거리를 푼다.
    # 카메라의 좌우 위치는 고정하지 않아 손목 장착 오프셋을 흡수한다.
    solutions = []
    axes = np.array([np.append(fwd, 0.), [0., 0., 1.]])
    for shoulder, elbow, wrist in [(-75, 95, -90), (-95, 130, 0), (-65, 68, -22), (-70, 80, 0)]:
        q = np.deg2rad([0, shoulder, elbow, -110, -90, wrist]).astype(float)
        for _ in range(120):
            err, _, _ = motion._pose_error(q, front_pos, front_q)
            e = np.r_[axes @ err[:3], err[3:]]
            if np.linalg.norm(e[:2]) < 0.012 and np.linalg.norm(e[2:]) < 0.05:
                break
            jac = np.empty((5, 5))
            for j in range(1, 6):
                q1 = q.copy()
                q1[j] += 1e-5
                e1, _, _ = motion._pose_error(q1, front_pos, front_q)
                jac[:, j - 1] = (np.r_[axes @ e1[:3], e1[3:]] - e) / 1e-5
            q[1:] -= jac.T @ np.linalg.solve(jac @ jac.T + 0.01 ** 2 * np.eye(5), e)
            q[1:] = np.clip(q[1:], motion.limits[motion.arm][1:, 0], motion.limits[motion.arm][1:, 1])
        if np.linalg.norm(e[:2]) < 0.012 and np.linalg.norm(e[2:]) < 0.05 and motion._within_limits(motion.arm, q):
            limits = motion.limits[motion.arm]
            for j in range(1, 6):
                equivalent = [q[j] + 2 * math.pi * k for k in range(-2, 3)
                              if limits[j, 0] <= q[j] + 2 * math.pi * k <= limits[j, 1]]
                q[j] = min(equivalent, key=lambda angle: abs(angle - home[j]))
            solutions.append(q.copy())
    if not solutions:
        raise ValueError('front_observe_no_ik')
    # 어깨를 뒤로 접는 기존 HOME 분기를 우선한다.
    solution = min(solutions, key=lambda q: 4.0 * abs(q[1] - home[1]) + np.linalg.norm(q[2:] - home[2:]))
    return solution
