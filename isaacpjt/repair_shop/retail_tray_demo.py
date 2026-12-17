"""Opt-in Isaac scene and physical pick cycle for the retail trolley."""
import math
import time
from pathlib import Path

import yaml

import numpy as np
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade

import arm_link as arm
from wrist_cam_bridge import WristCamBridge


BOTTLES = ('washer_fluid', 'engine_oil')
RETAIL_ITEMS = (*BOTTLES, 'bulb_box')


def prepare(stage, cfg):
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import create_viewport_window, get_viewport_from_window_name
    from omni.kit.viewport.window import get_viewport_window_instances
    import omni.ui as ui
    import wrist_cam_bridge

    demo = cfg['retail_tray_demo']
    with (Path(__file__).resolve().parents[2] / 'repair_common/config/assets.yaml').open() as stream:
        box_sizes = yaml.safe_load(stream)['assets']['bulb_box']
    box_factor = box_sizes['retail_demo_size_m'][0] / box_sizes['size_m'][0]
    with (Path(__file__).resolve().parents[2] / 'repair_common/config/assets.yaml').open() as stream:
        stock_mass = float(yaml.safe_load(stream)['assets']['stock_box_l']['mass_kg'])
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
        robot.ClearXformOpOrder()
        robot.AddTransformOp(opSuffix="retailDemo").Set(old * base.GetInverse() * target)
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
            item_xform = UsdGeom.Xformable(prim)
            target = Gf.Transform(matrix * Gf.Matrix4d().SetTranslate(delta) * parent.GetInverse())
            item_xform.ClearXformOpOrder()
            translate = prim.GetAttribute('xformOp:translate')
            orient = prim.GetAttribute('xformOp:orient')
            scale = prim.GetAttribute('xformOp:scale')
            if not translate:
                item_xform.AddTranslateOp()
            if not orient:
                item_xform.AddOrientOp()
            if not scale:
                item_xform.AddScaleOp()
            prim.GetAttribute('xformOpOrder').Set(['xformOp:translate', 'xformOp:orient', 'xformOp:scale'])
            prim.GetAttribute('xformOp:translate').Set(target.GetTranslation())
            prim.GetAttribute('xformOp:orient').Set(Gf.Quatf(target.GetRotation().GetQuat()))
            scale_value = target.GetScale() * (box_factor if name == 'bulb_box' else 1.0)
            prim.GetAttribute('xformOp:scale').Set(Gf.Vec3f(scale_value))
            if name == 'bulb_box':
                # Recompute after scaling: the box artwork is part of its bounds.
                scaled = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(prim).ComputeAlignedRange()
                correction = deck.GetMax()[2] + .002 - scaled.GetMin()[2]
                p = prim.GetAttribute('xformOp:translate').Get()
                prim.GetAttribute('xformOp:translate').Set(p + Gf.Vec3d(0, 0, correction))
                UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(False)
                UsdPhysics.CollisionAPI.Apply(prim)
                cfg['items'][name].pop('blocked_reason', None)
                cfg['items'][name].update(prim=item['prim'], approach='side')
            if name in BOTTLES:
                cfg['items'][name].update(prim=item['prim'], approach='side')
            bodies = [child for child in Usd.PrimRange(prim) if child.HasAPI(UsdPhysics.RigidBodyAPI)]
            colliders = [child for child in Usd.PrimRange(prim) if child.HasAPI(UsdPhysics.CollisionAPI)]
            if len(bodies) != 1 or not colliders:
                raise RuntimeError(f'{name}: expected one rigid body and at least one collider')
            body = bodies[0]
            rb = UsdPhysics.RigidBodyAPI(body)
            rb.CreateRigidBodyEnabledAttr(True)
            rb.CreateKinematicEnabledAttr(False)
            mass = UsdPhysics.MassAPI.Apply(body)
            mass.CreateMassAttr(stock_mass)
            physx = PhysxSchema.PhysxRigidBodyAPI.Apply(body)
            physx.CreateDisableGravityAttr(False)
            physx.CreateEnableCCDAttr(False)
            physx.CreateLinearDampingAttr(0.0)
            physx.CreateAngularDampingAttr(0.05)
            for collider in colliders:
                UsdPhysics.CollisionAPI(collider).CreateCollisionEnabledAttr(True)
                UsdShade.MaterialBindingAPI.Apply(collider).UnbindDirectBinding('physics')
            print(f'[retail_stock_physics] {name}: dynamic gravity=on mass={stock_mass}kg colliders={len(colliders)} default friction', flush=True)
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
        if self.op != 'pick' or self.arg not in RETAIL_ITEMS:
            return self._fail_plan('retail_demo_items_only')
        if self._cv_pose_world() is None:
            return self._fail_plan('retail_camera_pose_required')
        self.pick_to_base_tray = True
        plan = super()._plan()
        if self.op == 'pick' and self.arg in RETAIL_ITEMS and any(name == 'lift' for name, _ in plan):
            self._install_contact_monitor()
            index = next(i for i, (name, _) in enumerate(plan) if name == 'lift')
            plan.insert(index, ('verify_pad_contacts', self._verify_pad_contacts))
        return plan

    def _install_contact_monitor(self):
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools

        stage = arm._stage()
        root = self.rcfg['prim']
        self._contact_times = {}
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            bodies = [stage.GetPrimAtPath(arm.resolve_rigid_body_path(self.item_path))]
            bodies.extend(p for p in Usd.PrimRange(stage.GetPrimAtPath(root))
                          if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().startswith('gripper_'))
            for body in bodies:
                PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr().Set(0.0)

        def on_contact(headers, data):
            for header in headers:
                paths = [str(PhysicsSchemaTools.intToSdfPath(c)) for c in (header.collider0, header.collider1)]
                for item, other in (paths, paths[::-1]):
                    if not (item == self.item_path or item.startswith(self.item_path + '/')):
                        continue
                    if not other.startswith(root + '/gripper_') or 'finger_pad' not in other:
                        continue
                    if header.num_contact_data <= 0:
                        continue
                    for side in ('left', 'right'):
                        if side in other:
                            self._contact_times[side] = time.monotonic()
        self._contact_subscription = get_physx_simulation_interface().subscribe_contact_report_events(on_contact)

    def _verify_pad_contacts(self):
        now = time.monotonic()
        if not hasattr(self, '_contact_verify_start'):
            self._contact_verify_start = now
        recent = {side for side, timestamp in self._contact_times.items() if now - timestamp < 1.0}
        if recent == {'left', 'right'}:
            print(f'[retail_contact] {self.arg} both pads confirmed before lift', flush=True)
            self._contact_subscription = None
            return 'done'
        if now - self._contact_verify_start >= 3.0:
            self.reason = 'bilateral_pad_contact_unconfirmed'
            self.held.clear()
            self._contact_subscription = None
            print(f'[retail_contact] {self.arg} lift blocked; recent pads={sorted(recent)}', flush=True)
            return 'fail'
        return 'running'

    def close(self):
        self._contact_subscription = None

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

    def _physics_pose(self):
        if not hasattr(self, '_retail_rigid_view'):
            from isaacsim.core.prims import RigidPrim
            self._retail_rigid_view = RigidPrim(
                prim_paths_expr=arm.resolve_rigid_body_path(self.item_path),
                name='retail_grasp_rigid_view')
            self._retail_rigid_view.initialize()
        if not self._retail_rigid_view.is_physics_handle_valid():
            return None
        pos, quat = self._retail_rigid_view.get_world_poses()
        return np.asarray(pos[0], dtype=float), np.asarray(quat[0], dtype=float)

    def _grab_side(self):
        result = super()._grab_side()
        if result == 'done':
            obj, tcp = self._physics_pose(), arm.world_pose(self.rcfg['tcp_prim'])
            if obj is None or tcp is None:
                self.reason = 'retail_physics_pose_unavailable'
                self.held.clear()
                return 'fail'
            self._retail_grab_z = obj[0][2]
            self._retail_grab_relative = arm.q_rot(arm.q_inv(tcp[1]), obj[0] - tcp[0])
            if self.arg == 'engine_oil':
                self.m.tighten_grip(.12)
        return result

    def _check_grasp(self):
        obj, tcp = self._physics_pose(), arm.world_pose(self.rcfg['tcp_prim'])
        if obj is None or tcp is None:
            self.reason = 'retail_physics_pose_unavailable'
            self.held.clear()
            return 'fail'
        rise = float(obj[0][2] - self._retail_grab_z)
        rel = arm.q_rot(arm.q_inv(tcp[1]), obj[0] - tcp[0])
        slip = float(np.linalg.norm(rel - self._retail_grab_relative))
        print(f'[retail_physics] {self.arg} lift={rise:.4f} m relative_change={slip:.4f} m', flush=True)
        if rise < .035 or slip > .05:
            self.reason = 'retail_physics_grasp_unconfirmed'
            self.held.clear()
            return 'fail'
        return 'done'

    def _goto_side_base_tray(self, along, height):
        if getattr(self, '_side_tray_place_info', None) is None:
            slot_name = {'washer_fluid': 'toolbox_A', 'engine_oil': 'toolbox_B', 'bulb_box': 'spare'}[self.arg]
            slot = self.rcfg.get('base_tray_slots', {}).get(slot_name)
            pose = arm.world_pose(slot) if slot else None
            if pose is None:
                self.reason = 'integrated_slot_missing'
                return 'fail'
            point = pose[0].copy()
            point[2] += self.held['neck_h'] + 0.015
            self._side_tray_place_info = self._choose_rear_side_pose(point)
            self._retail_target_slot = slot
            print(f'[retail_slot] {self.arg} target={slot} floor={pose[0].round(3)} m', flush=True)
        tcp, direction, quat = self._side_tray_place_info
        return self.m.goto(tcp + along * direction + np.array([0., 0., height]), quat)

    def _mark_in_base_tray(self):
        from pxr import UsdGeom
        slot = arm._stage().GetPrimAtPath(getattr(self, '_retail_target_slot', ''))
        pose = arm.world_pose(str(slot.GetPath())) if slot and slot.IsValid() else None
        item = self.held.get('item', '')
        points = arm._live_mesh_points_world(item) if item else None
        source = arm.world_pose(arm.resolve_rigid_body_path(item)) if item else None
        physical = self._physics_pose() if item else None
        if points is not None and source is not None and physical is not None:
            source_rotation = arm._quat_to_rotm(source[1])
            physical_rotation = arm._quat_to_rotm(physical[1])
            points = ((points - source[0]) @ source_rotation) @ physical_rotation.T + physical[0]
        else:
            points = None
        size = slot.GetCustomDataByKey('tray:size_m') if pose else None
        if pose is None or points is None or size is None:
            self.reason = 'integrated_slot_unverifiable'
            return 'fail'
        rotation = arm._quat_to_rotm(pose[1])
        local = (points - pose[0]) @ rotation
        low, high = np.percentile(local, (1, 99), axis=0)
        inside = (low[0] >= -float(size[0])/2 - .01 and high[0] <= float(size[0])/2 + .01
                  and low[1] >= -float(size[1])/2 - .01 and high[1] <= float(size[1])/2 + .01
                  and -.025 <= low[2] <= .05)
        print(f'[retail_slot] {self.arg} bounds={low.round(3)}..{high.round(3)} m inside={inside}', flush=True)
        if not inside:
            self.reason = 'integrated_slot_settle_failed'
            return 'fail'
        self.held.clear()
        return 'done'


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
