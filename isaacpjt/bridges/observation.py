"""Wrist observation motion. Only the per-robot executor advances it."""

import numpy as np

from shop_config import load_common, robot_model

OBSERVATION = load_common('manipulation/observation_profiles.yaml')
PROFILES = OBSERVATION['profiles']
WAYPOINTS = robot_model()['waypoints_deg']


class Observation:
    _STOCK_TOP_CLEAR_Q = np.deg2rad([0.0, -110.0, 85.0, -65.0, -90.0, 0.0])

    def __init__(self):
        self.active = False
        self.via_done = False
        self.retract_via_done = False
        self.goal = None
        self.settled_at = None
        self.token = None

    def _home(self, arm, camera, *, failed=False):
        self.active = self.via_done = self.retract_via_done = False
        self.goal = self.settled_at = None
        if self.token is not None:
            camera.complete_after_home(failed=failed)
        arm._start_home()

    def step(self, arm, camera, sim_time, wall_time):
        """Return True while observation reserves the arm, including its retreat."""
        token = camera.scan_id
        if self.token != token:
            self.token = token
            self.via_done = False
            self.retract_via_done = False
            self.goal = self.settled_at = None
        front = token is not None and camera.scan_front
        oblique = token is not None and getattr(camera, 'scan_oblique', False)
        retail = token is not None and getattr(camera, 'scan_retail', False)
        stock = getattr(camera, 'stock_item', None) if token is not None else None
        deadline = camera.scan_until if token is not None else camera.observe_until
        if not self.active and wall_time >= deadline and token is None:
            return False

        profile = PROFILES['retail_shelf' if retail else 'toolbox_front' if front else 'workbench_top']
        self.active = True
        if wall_time >= deadline:
            if not front and not retail and arm.motion._ready():
                retract_q = (
                    self._STOCK_TOP_CLEAR_Q if (stock and not camera.stock_front)
                    else np.deg2rad(WAYPOINTS[profile['via']]) if not stock
                    else None
                )
                if retract_q is not None and not self.retract_via_done:
                    if arm.motion.goto_joints(retract_q) == 'running':
                        camera.publish_tf(sim_time)
                        return True
                    self.retract_via_done = True
            self._home(arm, camera)
            return True

        camera.prepare_capture()
        if not arm.motion._ready():
            return True
        if front:
            from toolbox_grasp.front_scan import FRONT_HOME, front_scan_joints

            if self.goal is None:
                status = arm.motion.goto_joints(FRONT_HOME)
                if status == 'running':
                    return True
                if status != 'done':
                    self._home(arm, camera, failed=True)
                    return True
                try:
                    self.goal = front_scan_joints(arm.motion, arm.rcfg, camera.cam_prim)
                except (ValueError, RuntimeError) as exc:
                    print(f'[toolbox] SCAN_FAILED {arm.rcfg["name"]}: {exc}', flush=True)
                    self._home(arm, camera, failed=True)
                    return True
        elif stock:
            if self.goal is None:
                from arm_link import robot_base_path, world_pose
                from arm_skills.suction_transfer import (
                    select_stock_prim, stock_at_dock, stock_front_target, stock_observation_target,
                    stock_station_matches, suction_can_load,
                )

                try:
                    skills_cfg = load_common('manipulation/skills.yaml')
                    if arm.rcfg.get('hardware') != 'suction' or not suction_can_load(arm.held, stock, skills_cfg):
                        raise ValueError('stock observation exceeds suction tray capacity')
                    profile = skills_cfg['suction_transfers'][arm.rcfg['name']][stock]
                    selected = select_stock_prim(profile, arm.held)
                    if not selected:
                        raise ValueError('stock candidate prims exhausted')
                    profile = {**profile, 'object_prim': selected}
                    if profile.get('arm_path_surveyed') is not True and not arm.cfg.get('stock_validation'):
                        raise ValueError('stock observation requires a station survey')
                    base = world_pose(robot_base_path(arm.rcfg))
                    if base is None:
                        raise ValueError('stock observation base pose unavailable')
                    if camera.stock_front:
                        scan_cfg = profile['stock_pick']
                        pos_tol = float(scan_cfg.get('scan_position_tolerance_m', profile['position_tolerance_m']))
                        yaw_tol = float(scan_cfg.get('scan_yaw_tolerance_rad', profile['yaw_tolerance_rad']))
                        if not stock_station_matches(*base, scan_cfg['location'], pos_tol, yaw_tol):
                            raise ValueError(
                                f"stock scan station is unverified (pos={base[0][:2].round(3).tolist()}, tol={pos_tol})"
                            )
                        self.goal = stock_front_target(arm.motion, base[0], camera.cam_prim,
                                                       arm.rcfg['tcp_prim'], profile)
                    else:
                        if not stock_at_dock(*base, profile):
                            raise ValueError('stock approach station is unverified')
                        self.goal = stock_observation_target(arm.motion, base[1], profile)
                except (KeyError, TypeError, ValueError) as exc:
                    print(f'[stock] observation unavailable: {exc}', flush=True)
                    self._home(arm, camera, failed=True)
                    return True
            if not camera.stock_front and not self.via_done:
                via_status = arm.motion.goto_joints(self._STOCK_TOP_CLEAR_Q)
                if via_status == 'fail':
                    self._home(arm, camera, failed=True)
                    return True
                if via_status != 'done':
                    camera.publish_tf(sim_time)
                    return True
                self.via_done = True
            profile = PROFILES['workbench_top']
        elif retail:
            if self.goal is None:
                from retail_grasp.retail_plan import load_config
                from retail_grasp.retail_scan import observe_joints

                pose = load_config().get('scan_pose', {})
                try:
                    self.goal = observe_joints(arm.motion, arm.rcfg, camera.cam_prim,
                                               tilt_deg=float(pose.get('tilt_deg', 8.0)),
                                               cam_height=float(pose.get('cam_height_m', 1.05)),
                                               forward_m=float(pose.get('forward_m', 0.30)))
                except (ValueError, RuntimeError) as exc:
                    print(f'[retail] observation failed {arm.rcfg["name"]}: {exc}', flush=True)
                    self._home(arm, camera, failed=True)
                    return True
        elif oblique:
            from arm_link import q_rot, robot_base_path, world_pose
            from arm_skills.worker_tray import oblique_goal, worker_tray_surface

            if not self.via_done:
                status = arm.motion.goto_joints(np.deg2rad(WAYPOINTS[profile['via']]))
                if status == 'fail':
                    self._home(arm, camera, failed=True)
                if status != 'done':
                    return True
                self.via_done = True
            if self.goal is None:
                try:
                    base_pos, base_q = world_pose(robot_base_path(arm.rcfg))
                    fwd, left, _ = arm.cfg['place_targets']['tray']['offset']
                    surface = worker_tray_surface(base_pos + q_rot(base_q, np.array([fwd, left, 0.])))
                    self.goal = oblique_goal(arm.motion, base_pos, camera.cam_prim, arm.rcfg['tcp_prim'],
                                             surface, PROFILES['workbench_empty_slot'])
                except (ValueError, RuntimeError, TypeError) as exc:
                    print(f'[toolbox] oblique observation failed: {exc}', flush=True)
                    self._home(arm, camera, failed=True)
                    return True
            status = arm.motion.goto(*self.goal)
            if status != 'done':
                self.settled_at = None
                if status == 'fail':
                    self._home(arm, camera, failed=True)
                return True
            if self.settled_at is None or sim_time < self.settled_at:
                self.settled_at = sim_time
            if sim_time - self.settled_at >= profile['settle_sim_s']:
                camera.publish_capture(sim_time, front=False)
            return True
        else:
            self.goal = np.deg2rad(profile['target_deg'])
            if arm.cfg.get('retail_tray_demo_active'):
                self.goal[[0, 3]] = np.deg2rad(arm.cfg['retail_tray_demo']['observation_yaw_wrist_deg'])
            if not self.via_done:
                current = arm.motion._positions(arm.motion.arm)
                near = np.max(np.abs(self.goal - current)) < np.deg2rad(profile['near_target_deg'])
                status = 'done' if near else arm.motion.goto_joints(np.deg2rad(WAYPOINTS[profile['via']]))
                if status == 'fail':
                    self._home(arm, camera, failed=True)
                if status != 'done':
                    return True
                self.via_done = True

        status = arm.motion.goto(*self.goal) if stock else arm.motion.goto_joints(self.goal)
        if status != 'done':
            self.settled_at = None
            if status == 'fail':
                self._home(arm, camera, failed=True)
            else:
                camera.publish_tf(sim_time)
            return True
        if self.settled_at is None or sim_time < self.settled_at:
            self.settled_at = sim_time
        if sim_time - self.settled_at >= profile['settle_sim_s']:
            camera.publish_capture(sim_time, front=front)
        return True
