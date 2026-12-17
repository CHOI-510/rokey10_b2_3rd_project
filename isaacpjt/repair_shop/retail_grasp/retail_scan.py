"""진열대 스캔 보조 (Isaac 런타임): 관측 관절해 · 카메라 촬영 · 추론 호출 · 마스크 → 월드 점."""
import json
import math
import os
import subprocess
from pathlib import Path

import numpy as np

from arm_link import _quat_to_rotm, _rotm_to_quat, q_rot, robot_base_path, world_pose, yaw_quat

FRONT_HOME = np.deg2rad([0, -95, 130, 55, 90, 0])
HERE = Path(__file__).resolve().parent


def cam_path_of(rcfg):
    return f"{rcfg['prim']}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color"


def observe_joints(motion, rcfg, cam_path, *, tilt_deg=8.0, cam_height=1.05, forward_m=0.30):
    """toolbox_grasp/front_scan.py 와 같은 J1 고정 5축 풀이. 기울기 · 카메라 높이를 인자로 받는다 (낮은 층 근접 관측용)."""
    home = FRONT_HOME
    base_p, base_q = world_pose(robot_base_path(rcfg))
    fwd = q_rot(yaw_quat(base_q), np.array([1., 0., 0.]))[:2]
    left = np.array([-fwd[1], fwd[0]])
    cp, cq = world_pose(cam_path)
    tp, tq = world_pose(rcfg['tcp_prim'])
    tool_r = _quat_to_rotm(tq)
    rel_p = tool_r.T @ (np.asarray(cp) - np.asarray(tp))
    rel_r = tool_r.T @ _quat_to_rotm(cq)
    tilt = math.radians(tilt_deg)
    f3, up3 = np.append(fwd, 0.), np.array([0., 0., 1.])
    desired_cam = np.column_stack((np.append(-left, 0.), math.sin(tilt) * f3 + math.cos(tilt) * up3,
                                   -math.cos(tilt) * f3 + math.sin(tilt) * up3))
    desired_tool = desired_cam @ rel_r.T
    camera_pos = np.array([*base_p[:2], cam_height]) + np.append(fwd * forward_m, 0.)
    front_pos = camera_pos - desired_tool @ rel_p
    front_q = _rotm_to_quat(desired_tool)
    motion.ik.set_robot_base_pose(*world_pose(motion.base))
    axes = np.array([np.append(fwd, 0.), [0., 0., 1.]])
    sols = []
    for shoulder, elbow, wrist in [(-75, 95, -90), (-95, 130, 0), (-65, 68, -22), (-70, 80, 0), (-60, 60, -45), (-80, 100, -60)]:
        q = np.deg2rad([0, shoulder, elbow, -110, -90, wrist]).astype(float)
        for _ in range(160):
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
            lim = motion.limits[motion.arm]
            for j in range(1, 6):
                eq = [q[j] + 2 * math.pi * k for k in range(-2, 3) if lim[j, 0] <= q[j] + 2 * math.pi * k <= lim[j, 1]]
                q[j] = min(eq, key=lambda a: abs(a - home[j]))
            sols.append(q.copy())
    if not sols:
        raise ValueError('observe_no_ik')
    return min(sols, key=lambda q: 4.0 * abs(q[1] - home[1]) + np.linalg.norm(q[2:] - home[2:]))


def run_inference(vision_python, weights, image_path, out_dir, classes='bulb_box,engine_oil,washer_fluid', confidence=0.15, pump_fn=None):
    import time
    env = os.environ.copy()
    for key in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH', 'LD_PRELOAD', 'PYTHONNOUSERSITE'):
        env.pop(key, None)
    cmd = [vision_python, str(HERE / 'retail_inference.py'), '--image', str(image_path), '--weights', str(weights),
           '--output', str(out_dir), '--classes', classes, '--confidence', str(confidence)]
    if pump_fn is None:
        subprocess.run(cmd, capture_output=True, text=True, timeout=120, check=True, env=env)
    else:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
        t0 = time.monotonic()
        while proc.poll() is None:
            if time.monotonic() - t0 > 120.0:
                proc.kill()
                raise subprocess.TimeoutExpired(cmd, 120.0)
            try:
                pump_fn()
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.03)
        out_s, err_s = proc.communicate()
        if proc.returncode != 0:
            raise subprocess.CalledProcessError(proc.returncode, cmd, output=out_s, stderr=err_s)
    return json.loads((Path(out_dir) / 'detections.json').read_text())


def mask_world_points(mask, depth, fx, fy, cx, cy, cam_rot, cam_pos):
    """마스크 안 유효 깊이 점 → 월드 (Isaac 카메라: -Z 시선, +Y 위). 중앙값 ±0.15 m 밖 점(뒷배경)은 제외."""
    valid = np.asarray(mask, bool) & np.isfinite(depth) & (depth > 0.2) & (depth < 10.0)
    rows, cols = np.nonzero(valid)
    if len(rows) < 30:
        raise ValueError('insufficient valid target depth')
    d = depth[valid]
    keep = np.abs(d - np.median(d)) <= 0.15
    rows, cols, d = rows[keep], cols[keep], d[keep]
    pts = np.column_stack(((cols - cx) * d / fx, -(rows - cy) * d / fy, -d))
    return pts @ np.asarray(cam_rot, float).reshape(3, 3).T + np.asarray(cam_pos, float).reshape(3)


def project_corners(corners_world, cam_rot, cam_pos, fx, fy, cx, cy, size):
    """월드 점 → 픽셀 (카메라 앞쪽만). 반환 (px (N,2), in_front (N,))."""
    rel = (np.asarray(corners_world, float) - np.asarray(cam_pos)) @ np.asarray(cam_rot, float).reshape(3, 3)
    in_front = rel[:, 2] < -1e-3
    z = np.where(in_front, -rel[:, 2], 1.0)
    return np.column_stack((rel[:, 0] * fx / z + cx, -rel[:, 1] * fy / z + cy)), in_front


def depth_world_points(depth, fx, fy, cx, cy, cam_rot, cam_pos, *, stride=2):
    """깊이 영상 전체 → 월드 점 (Isaac 카메라 -Z 시선, +Y 위). 필터 없음: 호출쪽이 영역 · 높이로 거른다."""
    d = np.asarray(depth, np.float32)[::stride, ::stride]
    rows, cols = np.nonzero(np.isfinite(d) & (d > 0.2) & (d < 10.0))
    dd = d[rows, cols]
    pts = np.column_stack(((cols * stride - cx) * dd / fx, -(rows * stride - cy) * dd / fy, -dd))
    return pts @ np.asarray(cam_rot, float).reshape(3, 3).T + np.asarray(cam_pos, float).reshape(3)
