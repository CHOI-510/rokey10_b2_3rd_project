"""Short loaded reverse using the work lease and a Collision Monitor command stream."""

import math
import time

import numpy as np

from arm_link import _quat_to_rotm, _rotm_to_quat, robot_base_path, world_pose
from shop_config import load_common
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
        future = sent = healthy = None
        still_since = still_pose = still_yaw = None

        while time.monotonic() < timeout:
            now = time.monotonic()
            if future is not None and future.done():
                if now - sent > 0.35 or not future.result().success:
                    raise RuntimeError('suction_retreat_drive_unverifiable')
                healthy = sent
                future = None
            if future is None and (sent is None or now - sent >= 0.10) and self.ready.service_is_ready():
                sent = now
                future = self.ready.call_async(self.trigger.Request())
            if healthy is None:
                yield
                continue
            if now - healthy > 0.35:
                raise RuntimeError('suction_retreat_drive_unverifiable')
            pos, quat = world_pose(self.path)
            rot = _quat_to_rotm(quat)
            yaw = math.atan2(rot[1, 0], rot[0, 0])
            delta = goal - pos[:2]
            remaining = -float(delta @ forward)
            lateral = delta + remaining * forward
            if (abs(math.remainder(yaw - target_yaw, math.tau)) > task.yaw_tol
                    or np.linalg.norm(lateral) > task.position_tol
                    or not -task.position_tol <= remaining <= 0.70 + task.position_tol):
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
                alpha = elapsed / 2.5
            arm_pos, arm_quat = world_pose(task.m.base)
            arm_rot = _quat_to_rotm(arm_quat)
            arm_goal = arm_pos + arm_rot @ (local - (0.10 * min_jerk(alpha), 0., 0.))
            arm_status = task.m.goto(arm_goal, _rotm_to_quat(arm_rot @ local_rot))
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
                    and elapsed >= 2.5 and arm_status == 'done'):
                future = self.lease.call_async(self.set_bool.Request(data=False))
                while not future.done() and time.monotonic() < timeout:
                    yield
                if not future.done() or not future.result().success:
                    raise RuntimeError('suction_retreat_stop_unverifiable')
                return
            yield
        raise RuntimeError('suction_retreat_timeout_unverifiable')
