"""Wrist observation motion. Only the per-robot executor advances it."""

import numpy as np

from shop_config import load_common, robot_model

OBSERVATION = load_common('manipulation/observation_profiles.yaml')
PROFILES = OBSERVATION['profiles']
WAYPOINTS = robot_model()['waypoints_deg']


class Observation:
    def __init__(self):
        self.active = False
        self.via_done = False
        self.goal = None
        self.settled_at = None
        self.token = None

    def _home(self, arm, camera, *, failed=False):
        self.active = self.via_done = False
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
            self.goal = self.settled_at = None
        front = token is not None and camera.scan_front
        deadline = camera.scan_until if token is not None else camera.observe_until
        if not self.active and wall_time >= deadline and token is None:
            return False

        profile = PROFILES['toolbox_front' if front else 'workbench_top']
        self.active = True
        if wall_time >= deadline:
            if not front and arm.motion._ready():
                if arm.motion.goto_joints(np.deg2rad(WAYPOINTS[profile['via']])) == 'running':
                    camera.publish_tf(sim_time)
                    return True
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
        else:
            self.goal = np.deg2rad(profile['target_deg'])
            if not self.via_done:
                current = arm.motion._positions(arm.motion.arm)
                near = np.max(np.abs(self.goal - current)) < np.deg2rad(profile['near_target_deg'])
                status = 'done' if near else arm.motion.goto_joints(np.deg2rad(WAYPOINTS[profile['via']]))
                if status == 'fail':
                    self._home(arm, camera, failed=True)
                if status != 'done':
                    return True
                self.via_done = True

        status = arm.motion.goto_joints(self.goal)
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
