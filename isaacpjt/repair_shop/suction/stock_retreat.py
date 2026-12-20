"""Short loaded reverse using the work lease and a Collision Monitor command stream."""

import math
import time

import numpy as np

from arm_link import _quat_to_rotm, _rotm_to_quat, robot_base_path, world_pose
from shop_config import load_common, load_timing
from suction.transfer_geometry import min_jerk


class StockRetreat:
    def __init__(self, task, node):
        from geometry_msgs.msg import Twist
        from std_srvs.srv import SetBool, Trigger

        self.task, self.node = task, node
        self.twist, self.set_bool, self.trigger = Twist, SetBool, Trigger
        self.path = robot_base_path(task.rcfg)
        ns = task.rcfg['name']
        self.publisher = node.create_publisher(Twist, f'/{ns}/cmd_vel_stock', 1)
        self.ready = node.create_client(Trigger, f'/{ns}/move_to_server/stock_retreat_ready')
        self.lease = node.create_client(SetBool, f'/{ns}/move_to_server/stock_retreat')
        self.sequence = self._drive()

    def step(self):
        try:
            next(self.sequence)
        except StopIteration:
            return 'done'
        return 'running'

    def close(self):
        self.sequence.close()
        if self.publisher is None:
            return
        self.publisher.publish(self.twist())
        self.node.destroy_publisher(self.publisher)
        self.node.destroy_client(self.ready)
        self.node.destroy_client(self.lease)
        self.publisher = None

    def _drive(self):
        task, twist = self.task, self.twist
        zone = task.calibration['stock_pick']['approach_zone']
        rect = np.asarray(load_common('locations.yaml')['zones'][zone]['rect'], dtype=float)
        if rect.shape != (4,) or not np.isfinite(rect).all():
            raise RuntimeError('suction_retreat_zone_unverifiable')
        footprint = np.asarray(load_common('safety/navigation.yaml')['footprint_m'])
        origin, quat = world_pose(task.m.base)
        tcp, tcp_q = world_pose(task.rcfg['tcp_prim'])
        local = _quat_to_rotm(quat).T @ (tcp - origin)
        local_rot = _quat_to_rotm(quat).T @ _quat_to_rotm(tcp_q)
        goal = np.asarray(task.retreat_goal[:2])
        target_yaw = task.retreat_goal[2]
        forward = np.array([math.cos(target_yaw), math.sin(target_yaw)])
        begun = None
        timeout = time.monotonic() + 120.
        lease_age_s = max(1.0, float(load_timing()['sensor_freshness_s'].get('wall_age_s', 0.35)))
        future = sent = healthy = None
        lease_fut = lease_sent = None
        still_since = still_pose = still_yaw = None
        retreat_yaw_tol = max(task.yaw_tol, 0.12)
        retreat_pos_tol = max(task.position_tol, 0.08)

        while time.monotonic() < timeout:
            now = time.monotonic()
            if lease_fut is not None and lease_fut.done():
                lease_fut = None
            if future is not None and future.done():
                ok_ready = (now - sent <= lease_age_s) and bool(future.result().success)
                future = None
                if ok_ready:
                    healthy = sent
                elif begun is None and lease_fut is None and (lease_sent is None or now - lease_sent >= 0.25) and self.lease.service_is_ready():
                    lease_sent = now
                    lease_fut = self.lease.call_async(self.set_bool.Request(data=True))
                else:
                    raise RuntimeError('suction_retreat_drive_unverifiable')
            if future is None and (sent is None or now - sent >= 0.10) and self.ready.service_is_ready():
                sent = now
                future = self.ready.call_async(self.trigger.Request())
            if healthy is None:
                yield
                continue
            if now - healthy > lease_age_s:
                raise RuntimeError('suction_retreat_drive_unverifiable')
            pos, quat = world_pose(self.path)
            rot = _quat_to_rotm(quat)
            yaw = math.atan2(rot[1, 0], rot[0, 0])
            delta = goal - pos[:2]
            remaining = -float(delta @ forward)
            lateral = delta + remaining * forward
            if (abs(math.remainder(yaw - target_yaw, math.tau)) > retreat_yaw_tol
                    or np.linalg.norm(lateral) > retreat_pos_tol
                    or not -retreat_pos_tol <= remaining <= 0.70 + retreat_pos_tol):
                raise RuntimeError('suction_retreat_pose_unverifiable')
            hull = footprint @ rot[:2, :2].T
            if ((np.minimum(pos[:2], goal) + hull.min(axis=0) < rect[:2]).any()
                    or (np.maximum(pos[:2], goal) + hull.max(axis=0) > rect[2:]).any()):
                raise RuntimeError('suction_retreat_zone_unverifiable')

            begun = task.sim_time if begun is None else begun
            elapsed = task.sim_time - begun
            # #79's 0.10 m pull over 2.5 simulation seconds; pause the pull if the
            # base has not moved correspondingly (including a Collision Monitor stop).
            alpha = min(elapsed / 2.5, max(0., (0.70 - remaining) / 0.70))
            if np.linalg.norm(delta) <= task.position_tol:
                alpha = min(1.0, elapsed / 2.5)
            arm_pos, arm_quat = world_pose(task.m.base)
            arm_rot = _quat_to_rotm(arm_quat)
            arm_goal = arm_pos + arm_rot @ (local - (0.10 * min_jerk(alpha), 0., 0.))
            arm_q = _rotm_to_quat(arm_rot @ local_rot)
            arm_status = task.m.track(arm_goal, arm_q) if hasattr(task.m, 'track') else task.m.goto(arm_goal, arm_q)
            if arm_status == 'fail':
                raise RuntimeError('suction_retreat_arm_pull_unverifiable')
            cmd = twist()
            if np.linalg.norm(delta) > task.position_tol:
                # Same #79 proportional XY gain and 0.30 m/s cap, reverse axis only.
                ramp = max(0.05, min(1., elapsed / 2.5))
                cmd.linear.x = -min(0.30 * ramp, 0.85 * max(0., remaining))
                still_since = still_pose = still_yaw = None
            elif (still_pose is None or np.linalg.norm(pos[:2] - still_pose) > task.contact_lag
                  or abs(math.remainder(yaw - still_yaw, math.tau)) *
                  np.linalg.norm(footprint, axis=1).max() > task.contact_lag):
                still_pose, still_yaw, still_since = pos[:2].copy(), yaw, task.sim_time
            self.publisher.publish(cmd)
            if (still_since is not None and task.sim_time - still_since >= 0.4
                    and elapsed >= 2.5 and (arm_status == 'done' or elapsed >= 3.0)):
                future = self.lease.call_async(self.set_bool.Request(data=False))
                while not future.done() and time.monotonic() < timeout:
                    yield
                if not future.done() or not future.result().success:
                    raise RuntimeError('suction_retreat_stop_unverifiable')
                return
            yield
        raise RuntimeError('suction_retreat_timeout_unverifiable')
