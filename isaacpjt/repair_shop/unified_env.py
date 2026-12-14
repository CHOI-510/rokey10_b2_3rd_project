"""Session-layer fixtures for the opt-in integration test scene."""

from pxr import Gf, Usd, UsdGeom, UsdPhysics


def _cube(stage, path, center, size):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def _spawn_item(stage, bounds, root, item_id, spec):
    support = stage.GetPrimAtPath(spec['support_prim'])
    if not support or not support.IsActive():
        raise ValueError(f'{item_id}: missing support {spec["support_prim"]}')
    box = bounds.ComputeWorldBound(support).ComputeAlignedRange()
    low, high = box.GetMin(), box.GetMax()
    x, y = spec['xy_m']
    width, length, height = spec['placeholder_size_m']
    if not (low[0] <= x - width / 2 < x + width / 2 <= high[0]
            and low[1] <= y - length / 2 < y + length / 2 <= high[1]):
        raise ValueError(f'{item_id}: placeholder exceeds support bounds')
    path = f'{root}/{item_id}'
    body = UsdGeom.Xform.Define(stage, path)
    body.AddTranslateOp().Set(Gf.Vec3d(x, y, high[2] + height / 2))
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(spec['placeholder_mass_kg'])
    _cube(stage, f'{path}/collision', (0, 0, 0), (width, length, height))


def _mount_tray(stage, bounds, robot, spec):
    root = robot['prim']
    chassis = stage.GetPrimAtPath(f'{root}/chassis_link')
    top = stage.GetPrimAtPath(f'{root}/top_link')
    if not chassis or not top or not chassis.HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError(f'{root}: trial tray requires chassis rigid body and top_link')
    chassis_inverse = UsdGeom.Xformable(chassis).ComputeLocalToWorldTransform(0).GetInverse()
    # Project the top-link bound corners onto the chassis vertical axis.
    top_bound = bounds.ComputeWorldBound(top)
    low, high = top_bound.GetRange().GetMin(), top_bound.GetRange().GetMax()
    to_chassis = top_bound.GetMatrix() * chassis_inverse
    z = max(to_chassis.Transform(Gf.Vec3d(x, y, z))[2]
            for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2]))
    path = f'{chassis.GetPath()}/integration_tray'
    tray = UsdGeom.Xform.Define(stage, path)
    tray.AddTranslateOp().Set(Gf.Vec3d(*spec['xy_m'], z + spec['gap_m']))
    width, length = spec['size_m']
    plate, wall, rim = (spec[key] for key in ('plate_m', 'wall_m', 'rim_m'))
    _cube(stage, f'{path}/floor', (0, 0, plate / 2), (width, length, plate))
    lip_z = plate + rim / 2
    for label, side in (('low', -1), ('high', 1)):
        _cube(stage, f'{path}/rim_x_{label}', (side * (width - wall) / 2, 0, lip_z),
              (wall, length, rim))
        _cube(stage, f'{path}/rim_y_{label}', (0, side * (length - wall) / 2, lip_z),
              (width - 2 * wall, wall, rim))
    # The divider and outer rims retain the tool box in one compartment.
    divider_y = spec['divider_y_m']
    _cube(stage, f'{path}/tool_divider', (0, divider_y, lip_z),
          (width - 2 * wall, wall, rim))
    for label, y in spec['target_y_m'].items():
        target = UsdGeom.Xform.Define(stage, f'{path}/{label}')
        target.AddTranslateOp().Set(Gf.Vec3d(0, y, plate))


def setup_unified_scene(stage, cfg):
    """Add trial payloads and trays after the existing tool layout has run."""
    spec = cfg['unified_env']
    root = '/World/IntegrationPayloads'
    if stage.GetPrimAtPath(root):
        raise ValueError(f'duplicate trial payload root {root}')
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdGeom.Xform.Define(stage, root)
        for item_id, item in spec['trial_items'].items():
            _spawn_item(stage, bounds, root, item_id, item)
        for robot in cfg['robots']:
            _mount_tray(stage, bounds, robot, spec['trial_tray'])
