"""Opt-in Isaac scene and physical pick cycle for the retail trolley."""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom

import arm_link as arm
from wrist_cam_bridge import WristCamBridge


BOTTLES = ('washer_fluid', 'engine_oil')


def prepare(stage, cfg):
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import create_viewport_window, get_viewport_from_window_name
    from omni.kit.viewport.window import get_viewport_window_instances
    import omni.ui as ui
    import wrist_cam_bridge

    demo = cfg['retail_tray_demo']
    robot_cfg = cfg['robots'][0]
    robot = UsdGeom.Xformable(stage.GetPrimAtPath(robot_cfg['prim']))
    cache = UsdGeom.XformCache()
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    deck = bounds.ComputeWorldBound(stage.GetPrimAtPath(demo['deck'])).ComputeAlignedRange()
    deck_center = deck.GetMidpoint()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        old = robot.GetLocalTransformation()
        heading = old.TransformDir(Gf.Vec3d(1, 0, 0))
        origin = old.ExtractTranslation()
        base = Gf.Matrix4d(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(math.atan2(heading[1], heading[0]))),
                           Gf.Vec3d(origin[0], origin[1], 0))
        x, y, yaw = demo['robot_pose']
        target = Gf.Matrix4d(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)), Gf.Vec3d(x, y, 0))
        robot.MakeMatrixXform().Set(old * base.GetInverse() * target)
        worker = stage.GetPrimAtPath(cfg['worker_walk']['prim'])
        if worker:
            worker.SetActive(False)
        for name, item in demo['items'].items():
            prim = stage.GetPrimAtPath(item['prim'])
            item_bounds = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
            center = item_bounds.GetMidpoint()
            dx, dy = item['trolley_xy_m']
            delta = Gf.Vec3d(deck_center[0] + dx - center[0], deck_center[1] + dy - center[1],
                             deck.GetMax()[2] + .002 - item_bounds.GetMin()[2])
            matrix = cache.GetLocalToWorldTransform(prim)
            parent = cache.GetLocalToWorldTransform(prim.GetParent())
            UsdGeom.Xformable(prim).MakeMatrixXform().Set(matrix * Gf.Matrix4d().SetTranslate(delta) * parent.GetInverse())
            if name in BOTTLES:
                cfg['items'][name].update(prim=item['prim'], approach='side')
            print(f'[retail_tray] {name} moved from shelf to trolley at ({center[0]+delta[0]:.3f}, {center[1]+delta[1]:.3f})', flush=True)

    wrist_cam_bridge._OBSERVE_Q = wrist_cam_bridge._OBSERVE_Q.copy()
    wrist_cam_bridge._OBSERVE_Q[[0, 3]] = np.deg2rad(demo['observation_yaw_wrist_deg'])
    viewport = get_viewport_from_window_name('Viewport')
    if viewport:
        viewport.set_active_camera('/OmniverseKit_Persp')
        set_camera_view((5, -1.5, 3.4), (1.5, 2, .55), viewport_api=viewport)
        color = next((w for w in get_viewport_window_instances() if w.title == 'Viewport 2'), None)
        if color is None:
            color = create_viewport_window('Viewport 2', width=640, height=403)
        color.viewport_api.set_active_camera(f"{robot_cfg['prim']}/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color")
        left, right = ui.Workspace.get_window('Viewport'), ui.Workspace.get_window('Viewport 2')
        if left and right:
            right.dock_in(left, ui.DockPosition.RIGHT, .45)
        color.visible = True
        return color
    return None


class RetailTask(arm.ArmTask):
    def _plan(self):
        if self.op != 'pick' or self.arg not in BOTTLES:
            return self._fail_plan('retail_demo_bottles_only')
        if self._cv_pose_world() is None:
            return self._fail_plan('retail_camera_pose_required')
        self.pick_to_base_tray = True
        return super()._plan()

    def _goto_side_item(self, along, height):
        if getattr(self, '_side_grab_info', None) is None:
            points = arm._live_mesh_points_world(self.item_path)
            detection = self._cv_pose_world()
            if points is None or detection is None:
                self.reason = 'retail_geometry_missing'
                return 'fail'
            observed, _ = detection
            low, high = np.percentile(points, (1, 99), axis=0)
            if np.any(observed < low - .03) or np.any(observed > high + .03):
                self.reason = 'retail_detection_outside_item'
                return 'fail'
            angles = np.linspace(0, np.pi / 2, 180, endpoint=False)
            axes = np.column_stack((np.cos(angles), np.sin(angles)))
            normals = np.column_stack((-axes[:, 1], axes[:, 0]))
            spans = np.ptp(points[:, :2] @ axes.T, axis=0)
            normal_spans = np.ptp(points[:, :2] @ normals.T, axis=0)
            best = int(np.argmin(spans * normal_spans))
            axis = axes[best] if spans[best] >= normal_spans[best] else normals[best]
            basis = np.column_stack((axis, [-axis[1], axis[0]]))
            footprint = points[:, :2] @ basis
            center = basis @ ((footprint.min(axis=0) + footprint.max(axis=0)) / 2)
            spec = self.cfg['retail_tray_demo']['items'][self.arg]
            z = low[2] + spec['grasp_height_ratio'] * (high[2] - low[2])
            direction = np.array([*axis, 0.])
            if np.dot(axis, center - self.base_p[:2]) < 0:
                direction = -direction
            if spec.get('approach_from_far_end', False):
                direction = -direction
            up = np.array([0., 0., .16])
            for approach in (direction, -direction):
                ref = np.array([*center, z]) - spec['entry_offset_m'] * approach
                tcp, unit, quat = self._side_quat_for_dir(approach, ref)
                pre = tcp - .15 * unit
                if all(self.m.can_reach(p, quat) for p in (pre + up, pre, tcp, tcp + up)):
                    self._side_grab_info = tcp, unit, quat, float(z - low[2])
                    print(f'[retail_tray] {self.arg} narrow-side approach={approach.round(3)} height={z:.3f} m', flush=True)
                    break
            else:
                self.reason = 'retail_narrow_side_unreachable'
                return 'fail'
        tcp, unit, quat, _ = self._side_grab_info
        return self.m.goto(tcp + along * unit + np.array([0., 0., height]), quat)

    def _grab_side(self):
        result = super()._grab_side()
        if result == 'done' and self.arg == 'engine_oil':
            self.m.tighten_grip(.015)
        return result

    def _goto_side_base_tray(self, along, height):
        if getattr(self, '_side_tray_place_info', None) is None:
            plate = self.rcfg['base_tray_prim'] + '/plate'
            pose = arm.world_pose(plate)
            box = arm._live_world_aabb(plate)
            if pose is None or box is None:
                self.reason = 'base_tray_geometry_missing'
                return 'fail'
            xy = self.cfg['retail_tray_demo']['items'][self.arg]['robot_tray_xy_m']
            center = pose[0] + arm.q_rot(arm.yaw_quat(pose[1]), np.array([*xy, 0.]))
            if self.arg == 'engine_oil':
                washer = arm._live_world_aabb(self.cfg['items']['washer_fluid']['prim'])
                if washer is None or np.all((center[:2] >= washer[0][:2] - .09) & (center[:2] <= washer[1][:2] + .09)):
                    self.reason = 'retail_oil_slot_blocked'
                    return 'fail'
            center[2] = box[1][2] + self.held['neck_h']
            self._side_tray_place_info = self._choose_rear_side_pose(center)
        tcp, direction, quat = self._side_tray_place_info
        return self.m.goto(tcp + along * direction + np.array([0., 0., height]), quat)

    def _mark_in_base_tray(self):
        result = super()._mark_in_base_tray()
        if result == 'done':
            self.held.clear()
        return result


class RetailColorBridge(WristCamBridge):
    """Live RGB uses a separate topic so detection still waits at its observation pose."""
    def __init__(self, node, robot_cfg, cfg):
        super().__init__(node, robot_cfg, cfg)
        self.color = node.create_publisher(self._Image, f'/{self.ns}/wrist_cam/color', 2)
        self.next_color = 0.

    def step(self, robot_arm, sim_time_sec):
        import time

        observing = super().step(robot_arm, sim_time_sec)
        now = time.monotonic()
        if now < self.next_color or not self._ensure_replicator():
            return observing
        self.next_color = now + self.period
        frame = np.asarray(self._ann_rgb.get_data())
        if frame.ndim == 3 and frame.shape[2] >= 3 and frame.size:
            rgb = np.ascontiguousarray(frame[:, :, :3], dtype=np.uint8)
            msg = self._Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(sim_time_sec * 1e9), 10**9)
            msg.header.frame_id = self.optical_frame
            msg.height, msg.width = rgb.shape[:2]
            msg.encoding, msg.step, msg.data = 'rgb8', 3 * msg.width, rgb.tobytes()
            self.color.publish(msg)
        return observing
