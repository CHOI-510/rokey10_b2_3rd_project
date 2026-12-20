"""Mecanum standoff approach and retreat for returning toolboxes to /World/ToolTable."""
from contextlib import nullcontext
import math

import numpy as np

from arm_link import (
    ArmTask, TOOLBOX_ITEMS, _quat_to_rotm, _stage, q_mul, robot_base_path, top_z, world_pose, yaw_quat,
)
from shop_config import load_common
from toolbox_grasp.mecanum_approach import approach_frames, exclusive_actuation
from toolbox_grasp.scan_geometry import approach_goal


class ToolboxRackReturn(ArmTask):
    """Approach the tool-table return slot at surveyed standoff, place the toolbox, and back out to the Nav2 station."""

    def __init__(self, *args, **kwargs):
        self.approaching = False
        self._drive_gen = None
        self._origin_goal = None
        self._sim_now = 0.0
        super().__init__(*args, **kwargs)

    def _resolve_rack_xy(self):
        item = self.held.get('item_id')
        if self.arg.startswith('rack_slot:'):
            from shop_config import resolve_toolbox_slot
            return resolve_toolbox_slot(item, self.arg.partition(':')[2])['xy']
        return self.cfg['unified_env']['toolbox_table_items'][item]['xy']

    def _plan(self):
        base_plan = super()._plan()
        if not (self.held.get('item_id') in TOOLBOX_ITEMS and self.held.get('in_base_tray')
                and (self.arg == 'rack' or self.arg.startswith('rack_slot:'))):
            return base_plan
        out = [
            ('rack_return_stow_pre', self.m.home),
            ('rack_return_approach', self._step_approach),
        ]
        out.extend(base_plan)
        out.append(('rack_return_retreat', self._step_retreat))
        return out

    def _drive_to(self, goal):
        base_path = robot_base_path(self.rcfg)
        stage = _stage()
        graph_path = self.rcfg.get('graph', '')
        graph = stage.GetPrimAtPath(graph_path) if graph_path else None
        isolated = self.rcfg.get('standalone_laser_frame') and graph and not graph.IsActive()
        ctx = nullcontext() if (isolated or not graph_path) else exclusive_actuation(stage, graph_path)
        self.approaching = True
        try:
            with ctx:
                yield
                arrived, _, _ = yield from approach_frames(
                    self.m, base_path, goal, lambda: self._sim_now, v_max=0.30, pos_tol_m=0.035,
                )
        finally:
            self.approaching = False
        return arrived

    def _refresh_base_frame(self):
        base = world_pose(robot_base_path(self.rcfg))
        if base is not None:
            self.base_p = base[0]
            self.base_yaw = yaw_quat(base[1])
            self.quat = q_mul(self.base_yaw, np.array(self.arm['grasp_quat'], dtype=float))
            self._place_pos = None
            self._place_quat = None

    def _step_approach(self):
        if self._drive_gen is None:
            base_path = robot_base_path(self.rcfg)
            bp = world_pose(base_path)
            if bp is None:
                self.reason = 'rack_return_base_pose_missing'
                return 'fail'
            rack_xy = self._resolve_rack_xy()
            dist = math.hypot(float(bp[0][0]) - float(rack_xy[0]), float(bp[0][1]) - float(rack_xy[1]))
            if dist <= 1.02:
                self._refresh_base_frame()
                return 'done'
            rot = _quat_to_rotm(bp[1])
            cur_yaw = math.atan2(rot[1, 0], rot[0, 0])
            self._origin_goal = (float(bp[0][0]), float(bp[0][1]), float(cur_yaw))
            profile = load_common('manipulation/observation_profiles.yaml')['profiles']['toolbox_front']
            standoff = float(profile['approach_standoff_m'])
            surface = float(top_z('/World/ToolTable/Top') or 0.45)
            table_yaw = -math.pi / 2.0
            goal = approach_goal(np.array([float(rack_xy[0]), float(rack_xy[1]), surface]), table_yaw, standoff)
            self._drive_gen = self._drive_to(goal)
        try:
            next(self._drive_gen)
            return 'running'
        except StopIteration as stop:
            self._drive_gen = None
            if not stop.value:
                self.reason = 'toolbox_rack_approach_timeout_unverifiable'
                return 'fail'
            self._refresh_base_frame()
            return 'done'

    def _step_retreat(self):
        if self._origin_goal is None:
            return 'done'
        if self._drive_gen is None:
            self._drive_gen = self._drive_to(self._origin_goal)
        try:
            next(self._drive_gen)
            return 'running'
        except StopIteration as stop:
            self._drive_gen = None
            self._origin_goal = None
            if not stop.value:
                self.reason = 'toolbox_rack_retreat_timeout_unverifiable'
                return 'fail'
            self._refresh_base_frame()
            return 'done'

    def step(self, sim_now):
        self._sim_now = float(sim_now)
        try:
            super().step(sim_now)
        except Exception as exc:
            print(f'[toolbox_return] {self.cid}: {exc}', flush=True)
            self.done, self.ok, self.reason = True, False, 'toolbox_rack_return_unverifiable'
        if self.done:
            self.close()

    def close(self):
        if self._drive_gen is not None:
            self._drive_gen.close()
            self._drive_gen = None
        self.approaching = False
