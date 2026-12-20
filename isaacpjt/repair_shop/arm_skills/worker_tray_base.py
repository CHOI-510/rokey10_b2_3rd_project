"""Guarded, calibrated base motion for an operating workbench placement."""

import math
import time

import numpy as np

from arm_link import _quat_to_rotm, _stage, robot_base_path, world_pose
from shop_config import load_common, load_timing, location
from toolbox_grasp.mecanum_approach import approach_frames, exclusive_actuation


class WorkerTrayBase:
    def __init__(self, task, node, profile, place):
        self.task, self.node = task, node
        try:
            self.joints = np.deg2rad(profile['carry_joints_deg'])
            self.envelope = np.asarray(profile['carry_bounds_m'], dtype=float)
            self.advance = float(profile['advance_m'])
            self.drift = float(profile['load_drift_m'])
            self.v_max = float(profile['max_velocity_mps'])
            self.timeout = float(profile['wall_timeout_s'])
            self.buffer = float(profile['stop_buffer_m'])
            self.pose_tol = float(profile['position_tolerance_m'])
            self.yaw_tol = float(profile['yaw_tolerance_rad'])
            self.joint_tol = math.radians(profile['joint_tolerance_deg'])
            zone = profile['motion_zone']
            if zone not in profile['zones']:
                raise ValueError('motion zone must be reserved')
            locations = load_common('locations.yaml')
            self.rect = np.asarray(locations['zones'][zone]['rect'], float)
            registered = location(place)
        except (KeyError, ValueError, TypeError) as exc:
            raise ValueError('worker_tray_mobile_calibration_missing') from exc
        limits = self.advance, self.drift, self.v_max, self.timeout, self.buffer, self.pose_tol, self.yaw_tol, self.joint_tol
        if (not all(math.isfinite(v) and v > 0 for v in limits) or self.joints.shape != (6,)
                or not np.isfinite(self.joints).all()
                or self.rect.shape != (4,) or not np.isfinite(self.rect).all()
                or self.envelope.shape != (4,) or not np.isfinite(self.envelope).all()
                or not (self.envelope[0] < 0 < self.envelope[2] and self.envelope[1] < 0 < self.envelope[3])):
            raise ValueError('worker_tray_mobile_calibration_invalid')
        base = np.asarray(task.base_p)
        heading = _quat_to_rotm(task.base_yaw)
        self.yaw = math.atan2(heading[1, 0], heading[0, 0])
        if (np.linalg.norm(base[:2] - registered[:2]) > self.pose_tol
                or abs(math.remainder(self.yaw - registered[2], math.tau)) > self.yaw_tol):
            raise ValueError('worker_tray_mobile_not_at_reserved_place')
        self.delta = self.advance * heading[:2, 0]
        self.origin = base[:2].copy()
        self.outstanding = False
        self._sequence = None

    def step(self, outbound):
        if not outbound and not self.outstanding:
            return 'done'
        if self._sequence is None:
            self._sequence = self._drive(outbound)
        try:
            next(self._sequence)
        except StopIteration:
            self._sequence = None
            if not outbound:
                self.outstanding = False
            return 'done'
        return 'running'

    def close(self):
        if self._sequence is not None:
            self._sequence.close()
            self._sequence = None

    def _load(self, path):
        item = world_pose(path)
        tcp = world_pose(self.task.rcfg['tcp_prim'])
        if item is None or tcp is None:
            raise RuntimeError('worker_tray_mobile_load_unverifiable')
        offset = _quat_to_rotm(tcp[1]).T @ (item[0] - tcp[0])
        if not np.isfinite(offset).all():
            raise RuntimeError('worker_tray_mobile_load_unverifiable')
        return offset

    def _drive(self, outbound):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_srvs.srv import Trigger

        task = self.task
        path = robot_base_path(task.rcfg)
        laser = f'{task.rcfg["prim"]}/chassis_link/RtxLidar'
        target = self.origin + self.delta if outbound else self.origin
        item = task.held.get('item_rb') if outbound else None
        if (outbound and (not item or task.held.get('in_base_tray') or not task.m._gripping)
                or not outbound and task.held.get('item')):
            raise RuntimeError('worker_tray_mobile_load_unverifiable')
        if item and task._check_toolbox_regrasp() != 'done':
            raise RuntimeError('worker_tray_mobile_load_unverifiable')
        freshness = load_timing()['sensor_freshness_s']
        wall_age_s = max(0.35, float(freshness.get('wall_age_s', 0.35)))
        scan_age_s = max(0.35, float(freshness.get('scan_age_s', 0.35)))
        initial_load = self._load(item) if item else None
        latest = gate_future = gate_stamp = None
        start = time.monotonic()
        sent = start
        gate = self.node.create_client(Trigger, f'/{task.rcfg["name"]}/move_to_server/toolbox_drive_ready')

        def poll_gate():
            nonlocal gate_future, gate_stamp, sent
            now = time.monotonic()
            if gate_future is not None and gate_future.done():
                if now - sent > wall_age_s or not gate_future.result().success:
                    raise RuntimeError('worker_tray_mobile_drive_gate_unverifiable')
                gate_stamp = sent
                gate_future = None
            if gate_future is None and (gate_stamp is None or now - sent >= 0.1) and gate.service_is_ready():
                sent = now
                gate_future = gate.call_async(Trigger.Request())
            return gate_stamp is not None and now - gate_stamp <= wall_age_s

        def receive(scan):
            nonlocal latest
            latest = scan, time.monotonic()

        def verify(pos, rotation):
            if not poll_gate():
                raise RuntimeError('worker_tray_mobile_drive_gate_unverifiable')
            if time.monotonic() - start >= self.timeout:
                raise RuntimeError('worker_tray_mobile_timeout_unverifiable')
            actual_joints = np.asarray(task.m._positions(task.m.arm))
            if (actual_joints.shape != self.joints.shape or not np.isfinite(actual_joints).all()
                    or np.max(np.abs(actual_joints - self.joints)) > self.joint_tol):
                raise RuntimeError('worker_tray_mobile_carry_pose_unverifiable')
            if item and (not task.m._gripping or np.linalg.norm(self._load(item) - initial_load) > self.drift):
                raise RuntimeError('worker_tray_mobile_load_unverifiable')
            yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            if abs(math.remainder(yaw - self.yaw, math.tau)) > self.yaw_tol:
                raise RuntimeError('worker_tray_mobile_heading_unverifiable')
            if latest is None or time.monotonic() - latest[1] > wall_age_s:
                raise RuntimeError('worker_tray_mobile_scan_stale_unverifiable')
            scan = latest[0]
            stamp = scan.header.stamp.sec + scan.header.stamp.nanosec / 1e9
            if scan.header.frame_id != 'laser' or not 0 <= task._mobile_sim_time - stamp <= scan_age_s:
                raise RuntimeError('worker_tray_mobile_scan_stale_unverifiable')
            laser_pose = world_pose(laser)
            if laser_pose is None:
                raise RuntimeError('worker_tray_mobile_laser_unverifiable')
            ranges = np.asarray(scan.ranges)
            valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
            if not np.any(valid):
                raise RuntimeError('worker_tray_mobile_scan_empty_unverifiable')
            angles = scan.angle_min + np.flatnonzero(valid) * scan.angle_increment
            local = ranges[valid, None] * np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
            points = (laser_pose[0] + local @ _quat_to_rotm(laser_pose[1]).T - pos) @ rotation
            delta = rotation.T @ np.array([*(target - pos[:2]), 0.])
            extent = np.clip(delta[:2], -self.buffer, self.buffer)
            lo = self.envelope[:2] + np.minimum(extent, 0)
            hi = self.envelope[2:] + np.maximum(extent, 0)
            corners = np.array([[x, y] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])])
            world = pos[:2] + corners @ rotation[:2, :2].T
            if (world.min(axis=0) < self.rect[:2]).any() or (world.max(axis=0) > self.rect[2:]).any():
                raise RuntimeError('worker_tray_mobile_zone_unverifiable')
            if np.any(np.all((points[:, :2] >= lo) & (points[:, :2] <= hi), axis=1)):
                raise RuntimeError('worker_tray_mobile_obstacle_unverifiable')

        subscription = self.node.create_subscription(
            LaserScan, f'/{task.rcfg["name"]}/scan', receive, qos_profile_sensor_data)
        try:
            while not (poll_gate() and latest is not None) and time.monotonic() - start < self.timeout:
                yield
            pos, quat = world_pose(path)
            verify(pos, _quat_to_rotm(quat))
            # From here any error or cancel requires stopped/manual recovery.
            self.outstanding = True
            with exclusive_actuation(_stage(), task.rcfg['graph']):
                yield
                arrived, _, _ = yield from approach_frames(
                    task.m, path, (*target, self.yaw), lambda: task._mobile_sim_time,
                    check_scan=verify, v_max=self.v_max, pos_tol_m=self.pose_tol, monitor_settle=True)
                pos, quat = world_pose(path)
                verify(pos, _quat_to_rotm(quat))
            if not arrived or np.linalg.norm(pos[:2] - target) > self.pose_tol:
                raise RuntimeError('worker_tray_mobile_goal_unverifiable')
        finally:
            self.node.destroy_subscription(subscription)
            self.node.destroy_client(gate)
