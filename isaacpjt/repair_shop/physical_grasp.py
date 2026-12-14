"""Single-wrench transfer in the running repair-shop scene."""
import math
from pathlib import Path

import numpy as np

from arm_link import ArmTask, q_inv, q_mul, q_rot, robot_base_path, world_pose, yaw_quat


def yaw(angle):
    return np.array([math.cos(angle / 2), 0., 0., math.sin(angle / 2)])


def setup_scene(stage, robot, cfg):
    """Author fixtures once, before World.reset(), in the current stage's session."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    spec = cfg['physical_grasp']
    root = f'/World/PhysicalGrasp/{robot["name"]}'
    base = robot_base_path(robot)
    base_prim = stage.GetPrimAtPath(base)
    if not base_prim.HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError(f'physical grasp requires a chassis rigid body: {base}')
    top = stage.GetPrimAtPath(f'{robot["prim"]}/top_link')
    if not top.IsValid():
        raise ValueError('physical grasp requires top_link for the onboard tray')
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    top_bound = bbox.ComputeRelativeBound(top, base_prim).ComputeAlignedRange()
    if top_bound.IsEmpty():
        raise ValueError('physical grasp requires top_link geometry')

    def frame(path, xyz, orientation):
        xf = UsdGeom.Xform.Define(stage, path)
        xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, xyz)))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*map(float, orientation)))
        return xf.GetPrim()

    def box(path, xyz, size):
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*map(float, xyz)))
        cube.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    tray = f'{base}/PhysicalGraspTray'
    targets = {'onboard': tray, 'rack': f'{root}/Rack', 'tray': f'{root}/ReceivingTray'}
    width, length = spec['tray_size']
    wall, rim, plate = 0.008, 0.035, 0.008
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        # The tray colliders belong to the existing chassis rigid body.
        frame(tray, [*spec['tray_xy'], top_bound.GetMax()[2] + 0.002 + plate], yaw(0))
        for path in targets.values():
            if path != tray:
                x, y, z, angle = spec['stations']['rack' if path == targets['rack'] else 'tray']
                frame(path, [x, y, z], yaw(angle))
            box(f'{path}/Plate', [0, 0, -plate / 2], [width, length, plate])
            for side, sign in [('A', -1), ('B', 1)]:
                box(f'{path}/X{side}', [sign * (width - wall) / 2, 0, rim / 2],
                    [wall, length, rim])
                box(f'{path}/Y{side}', [0, sign * (length - wall) / 2, rim / 2],
                    [width - 2 * wall, wall, rim])
        x, y, z, angle = spec['stations']['rack']
        item_path = f'{root}/Wrench'
        item = frame(item_path, [x, y, z + spec['rest_z']],
                     yaw(angle + spec['item_yaw']))
        asset = Path(__file__).resolve().parent / cfg['items']['wrench']['usd']
        if not asset.is_file() or not item.GetReferences().AddReference(str(asset.resolve())):
            raise ValueError(f'physical wrench asset could not be loaded: {asset}')
        body = UsdPhysics.RigidBodyAPI(item)
        if not body or not body.GetRigidBodyEnabledAttr().Get() or body.GetKinematicEnabledAttr().Get():
            raise ValueError('physical wrench must be a dynamic rigid body')
    robot['physical_paths'] = {**targets, 'item': item_path}


class PhysicalGraspTask(ArmTask):
    """Use the existing frame-step scheduler, without ArmTask's attach operations."""

    def _plan(self):
        self.paths = self.rcfg['physical_paths']
        self.spec = self.cfg['physical_grasp']
        self.item_path = self.paths['item']
        if self.op == 'pick':
            if self.arg != 'wrench':
                return self._fail_plan('unsupported_physical_item')
            if self.held:
                return self._fail_plan('already_loaded')
            self.source, self.destination = 'rack', 'onboard'
        else:
            if self.arg not in ('tray', 'rack'):
                return self._fail_plan('unknown_preset')
            if self.held.get('item') != self.item_path:
                return self._fail_plan('not_loaded')
            self.source, self.destination = 'onboard', self.arg
        return [
            ('source_pose', self._source_pose),
            ('open', lambda: self.m.gripper(False)),
            ('approach', lambda: self._move(self.grasp, self.arm['approach_height'])),
            ('descend', lambda: self._move(self.grasp)),
            ('close', self._close),
            ('lift', lambda: self._move(self.grasp, self.arm['lift_height'])),
            ('verify_lift', self._verify_lift),
            ('destination_pose', self._destination_pose),
            ('transfer', lambda: self._carry(self.spec['transfer_clearance'])),
            ('lower', lambda: self._carry(0.0)),
            ('release', lambda: self.m.gripper(False)),
            ('retreat', lambda: self._move(self.drop, self.spec['transfer_clearance'])),
            ('home', self.m.home),
            ('verify_placement', self._verify_placement),
        ]

    def _on_surface(self, obj, surface):
        local = q_rot(q_inv(surface[1]), obj[0] - surface[0])
        limits = np.asarray(self.spec['tray_size']) / 2 - 0.02
        return (np.all(np.abs(local[:2]) < limits)
                and abs(local[2] - self.spec['rest_z']) < 0.025)

    def _source_pose(self):
        obj = world_pose(self.item_path)
        surface = world_pose(self.paths[self.source])
        # Subsequent PICKs can recover the same wrench from the receiving tray.
        if self.op == 'pick' and obj is not None and surface is not None and not self._on_surface(obj, surface):
            surface = world_pose(self.paths['tray'])
        if obj is None or surface is None or not self._on_surface(obj, surface):
            return 'fail'
        self.start = obj[0]
        object_yaw = yaw_quat(obj[1])
        self.grasp = obj[0] + q_rot(object_yaw, self.spec['grasp_offset'])
        self.quat = q_mul(q_mul(object_yaw, yaw(-self.spec['item_yaw'])),
                          self.arm['grasp_quat'])
        return 'done'

    def _move(self, position, height=0.0):
        return self.m.goto(position + np.array([0., 0., height]), self.quat)

    def _close(self):
        result = self.m.gripper(True)
        if result == 'fail':
            return result
        # Contact can stop the fingers short of the unloaded angle limit.
        return 'done' if self._elapsed('closing_since') >= self.spec['close_seconds'] else 'running'

    def _elapsed(self, attr):
        now = self.m.world.current_time
        if not hasattr(self, attr):
            setattr(self, attr, now)
        return now - getattr(self, attr)

    def _verify_lift(self):
        obj = world_pose(self.item_path)
        tcp = world_pose(self.rcfg['tcp_prim'])
        if obj is None or tcp is None or obj[0][2] - self.start[2] < 0.05:
            return 'fail'
        self.carried = q_rot(q_inv(tcp[1]), obj[0] - tcp[0])
        return 'done' if np.linalg.norm(self.carried) < 0.12 else 'fail'

    def _destination_pose(self):
        surface = world_pose(self.paths[self.destination])
        if surface is None:
            return 'fail'
        self.drop = surface[0] + q_rot(surface[1], [0., 0., self.spec['rest_z'] + 0.015])
        self.drop -= q_rot(self.quat, self.carried)
        return 'done'

    def _carry(self, height):
        obj = world_pose(self.item_path)
        tcp = world_pose(self.rcfg['tcp_prim'])
        if obj is None or tcp is None:
            return 'fail'
        offset = q_rot(q_inv(tcp[1]), obj[0] - tcp[0])
        if np.linalg.norm(offset - self.carried) > 0.035:
            return 'fail'
        return self._move(self.drop, height)

    def _verify_placement(self):
        obj = world_pose(self.item_path)
        surface = world_pose(self.paths[self.destination])
        if obj is None or surface is None or not self._on_surface(obj, surface):
            return 'fail'
        if not hasattr(self, 'settled_at'):
            self.settled_at = obj[0]
        if np.linalg.norm(obj[0] - self.settled_at) > 0.005:
            return 'fail'
        if self._elapsed('settling_since') < self.spec['settle_seconds']:
            return 'running'
        if self.op == 'pick':
            self.held['item'] = self.item_path
        else:
            self.held.clear()
        return 'done'
