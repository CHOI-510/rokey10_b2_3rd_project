"""Place source toolbox assets, trace an Ampoule decal, and align the rack to the wall."""

import argparse
import json
import math
import os
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SCENE = ROOT / 'isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd'
ASSET_DIR = ROOT / 'repair_equipment/asset'
RACK = '/World/PartsRack'
BOX_SIZE = 0.14
SHELF_COUNT = 4
SLOTS_PER_SHELF = 8
TOOLBOX_CENTER_X = (0.233466, 1.183466, 2.183466, 3.133466)
TOOLBOX_Y = -9.25
TABLE_TOP_Z = 0.80
LAMP_SOURCE = Path('/home/rokey/Downloads/asset/Ampoule_usd/Ampoule.usd')
LAMP_PROFILE = ASSET_DIR / 'ampoule_outline.json'
TOOLBOX_SOURCES = {
    'A': Path('Toolbox_A_Gripper.usda'),
    'B': Path('Toolbox_B_Gripper.usda'),
}


def ops(prim):
    return UsdGeom.Xformable(prim).GetOrderedXformOps()


def convex_hull(points):
    points = sorted(set((float(p[0]), float(p[1])) for p in points))
    if len(points) <= 2:
        return points

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def lamp_shape_data():
    """Project the actual Ampoule USD glass, base, and filament to its XZ silhouette."""
    if LAMP_PROFILE.is_file():
        profile = json.loads(LAMP_PROFILE.read_text(encoding='utf-8'))
        return {name: [tuple(point) for point in points]
                for name, points in profile['shapes'].items()}
    if not LAMP_SOURCE.is_file():
        raise FileNotFoundError(f'missing Ampoule outline {LAMP_PROFILE} and source asset {LAMP_SOURCE}')
    bulb_stage = Usd.Stage.Open(str(LAMP_SOURCE))
    if not bulb_stage:
        raise RuntimeError(f'cannot open source bulb asset: {LAMP_SOURCE}')
    meters_per_unit = float(bulb_stage.GetMetadata('metersPerUnit') or 1.0)
    root = bulb_stage.GetDefaultPrim()
    if not root:
        raise RuntimeError(f'bulb asset has no default prim: {LAMP_SOURCE}')

    mesh_points = {}
    all_z = []
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        points = UsdGeom.Mesh(prim).GetPointsAttr().Get() or []
        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        projected = [(transform.Transform(point)[0], transform.Transform(point)[2])
                     for point in points]
        if not projected:
            continue
        mesh_points[prim.GetName()] = projected
        all_z.extend(p[1] for p in projected)

    required = ('Ampoule_Bulbe', 'Ampoule_Culot', 'Ampoule_Filament')
    if any(name not in mesh_points for name in required):
        raise RuntimeError(f'bulb asset geometry is incomplete: {sorted(mesh_points)}')
    z_min, z_max = min(all_z), max(all_z)
    target_height_m = 0.095
    source_height_m = (z_max - z_min) * meters_per_unit
    scale = target_height_m / source_height_m
    center_x = 0.5 * (min(p[0] for points in mesh_points.values() for p in points)
                      + max(p[0] for points in mesh_points.values() for p in points))

    shapes = {}
    for name in required:
        hull = convex_hull(mesh_points[name])
        shapes[name] = [
            ((x - center_x) * meters_per_unit * scale / BOX_SIZE,
             (z - z_min) * meters_per_unit * scale / BOX_SIZE - target_height_m / BOX_SIZE / 2.0)
            for x, z in hull
        ]
    return shapes


def add_lamp_mesh(stage, parent, name, outline, y, color):
    path = parent.GetPath().AppendChild(name)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(x, y, z) for x, z in outline])
    mesh.CreateFaceVertexCountsAttr([len(outline)])
    mesh.CreateFaceVertexIndicesAttr(list(range(len(outline))))
    UsdGeom.Gprim(mesh.GetPrim()).CreateDisplayColorPrimvar(UsdGeom.Tokens.constant).Set(
        [Gf.Vec3f(*color)])
    return mesh.GetPrim()


def add_ampoule_picture(stage, box_prim, shape_data):
    """Create a flat printed picture from the source Ampoule mesh silhouette."""
    for name in ('BulbIcon', 'BulbBase', 'LampShape_Bulbe', 'LampShape_Culot',
                 'LampShape_Filament'):
        old = box_prim.GetChild(name)
        if old:
            stage.RemovePrim(old.GetPath())
    face_y = -0.512
    add_lamp_mesh(stage, box_prim, 'LampShape_Bulbe', shape_data['Ampoule_Bulbe'],
                  face_y, (1.0, 0.79, 0.18))
    add_lamp_mesh(stage, box_prim, 'LampShape_Culot', shape_data['Ampoule_Culot'],
                  face_y - 0.002, (0.48, 0.25, 0.10))
    add_lamp_mesh(stage, box_prim, 'LampShape_Filament', shape_data['Ampoule_Filament'],
                  face_y - 0.004, (0.15, 0.13, 0.09))


def rack_translate_op(rack):
    return next(op for op in ops(rack)
                if op.GetOpType() == UsdGeom.XformOp.TypeTranslate)


def align_rack_to_wall(stage):
    rack = stage.GetPrimAtPath(RACK)
    wall = stage.GetPrimAtPath('/World/WallTop')
    if not rack or not wall:
        raise RuntimeError('PartsRack or WallTop is missing')
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    rack_range = cache.ComputeWorldBound(rack).ComputeAlignedRange()
    wall_range = cache.ComputeWorldBound(wall).ComputeAlignedRange()
    wall_inner_y = float(wall_range.GetMin()[1])
    delta_y = wall_inner_y - float(rack_range.GetMax()[1])
    translate = rack_translate_op(rack)
    current = translate.Get()
    translate.Set(Gf.Vec3d(float(current[0]), float(current[1]) + delta_y, float(current[2])))
    return delta_y


def add_toolbox_reference(stage, path, asset_path, center_x, label):
    root = UsdGeom.Xform.Define(stage, path).GetPrim()
    scene_dir = Path(stage.GetRootLayer().realPath).parent
    relative_asset = Path(os.path.relpath(asset_path, scene_dir)).as_posix()
    if not root.GetReferences().AddReference(relative_asset):
        raise RuntimeError(f'failed to reference toolbox asset {relative_asset} at {path}')
    xf = UsdGeom.Xformable(root)
    xf.AddTranslateOp().Set(Gf.Vec3d(center_x, TOOLBOX_Y, TABLE_TOP_Z))
    xf.AddRotateZOp().Set(0.0)
    root.CreateAttribute('toolbox:label', Sdf.ValueTypeNames.Token, custom=True).Set(label)
    root.CreateAttribute('toolbox:graspSide', Sdf.ValueTypeNames.Token, custom=True).Set(
        'positiveY_robot_facing')
    return root


def replace_toolboxes(stage):
    for label, source in TOOLBOX_SOURCES.items():
        asset_path = ASSET_DIR / source
        if not asset_path.is_file():
            raise FileNotFoundError(f'missing toolbox source copy: {asset_path}')
    existing = stage.GetPrimAtPath('/World/Toolboxes')
    if existing:
        stage.RemovePrim(existing.GetPath())
    UsdGeom.Xform.Define(stage, '/World/Toolboxes')

    items = []
    for i, x in enumerate(TOOLBOX_CENTER_X):
        label = 'A' if i < 2 else 'B'
        number = i + 1 if label == 'A' else i - 1
        path = f'/World/Toolboxes/ToolBox_{label}{number}'
        source = ASSET_DIR / TOOLBOX_SOURCES[label]
        items.append(add_toolbox_reference(stage, path, source, x, label))

    for old in ('Tool0', 'Tool1', 'Tool2'):
        placeholder = stage.GetPrimAtPath(f'/World/ToolTable/{old}')
        if placeholder and placeholder.IsActive():
            placeholder.SetActive(False)
    return items


def modify(stage):
    rack = stage.GetPrimAtPath(RACK)
    if not rack or not rack.IsActive():
        raise RuntimeError(f'missing active rack {RACK}')

    shape_data = lamp_shape_data()
    removed_middle = 0
    visible_boxes = 0
    for shelf in range(SHELF_COUNT):
        for slot in range(SLOTS_PER_SHELF):
            middle_path = f'{RACK}/Box_{shelf}_{slot}_Depth2'
            middle = stage.GetPrimAtPath(middle_path)
            if not middle:
                raise RuntimeError(f'missing center box {middle_path}')
            if middle.IsActive():
                middle.SetActive(False)
                removed_middle += 1
            for suffix in ('', '_Depth3'):
                prim = stage.GetPrimAtPath(f'{RACK}/Box_{shelf}_{slot}{suffix}')
                if not prim or not prim.IsActive():
                    raise RuntimeError(f'missing remaining box {prim.GetPath() if prim else suffix}')
                add_ampoule_picture(stage, prim, shape_data)
                visible_boxes += 1

    rack_delta_y = align_rack_to_wall(stage)
    replace_toolboxes(stage)
    return removed_middle, visible_boxes, rack_delta_y


def validate(stage):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    count = 0
    for shelf in range(SHELF_COUNT):
        for slot in range(SLOTS_PER_SHELF):
            for suffix in ('', '_Depth2', '_Depth3'):
                prim = stage.GetPrimAtPath(f'{RACK}/Box_{shelf}_{slot}{suffix}')
                expected_active = suffix != '_Depth2'
                if not prim or prim.IsActive() != expected_active:
                    raise AssertionError(f'wrong middle-box state: {prim.GetPath() if prim else suffix}')
                if expected_active:
                    scale = next(op.Get() for op in ops(prim)
                                 if op.GetOpType() == UsdGeom.XformOp.TypeScale)
                    if any(abs(float(v) - BOX_SIZE) > 1e-5 for v in scale):
                        raise AssertionError(f'wrong box size at {prim.GetPath()}: {scale}')
                    if not UsdPhysics.CollisionAPI(prim):
                        raise AssertionError(f'missing collision on {prim.GetPath()}')
                    required_shapes = ('LampShape_Bulbe', 'LampShape_Culot', 'LampShape_Filament')
                    if any(not prim.GetChild(name) for name in required_shapes):
                        raise AssertionError(f'missing Ampoule silhouette on {prim.GetPath()}')
                    count += 1
    if count != 64:
        raise AssertionError(f'found {count} visible stock boxes; expected 64')

    rack_range = cache.ComputeWorldBound(stage.GetPrimAtPath(RACK)).ComputeAlignedRange()
    wall_range = cache.ComputeWorldBound(stage.GetPrimAtPath('/World/WallTop')).ComputeAlignedRange()
    wall_inner_y = float(wall_range.GetMin()[1])
    if abs(float(rack_range.GetMax()[1]) - wall_inner_y) > 1e-4:
        raise AssertionError(f'rack is not flush to wall: rack maxY={rack_range.GetMax()[1]}, wall={wall_inner_y}')

    table = cache.ComputeWorldBound(stage.GetPrimAtPath('/World/ToolTable/Top')).ComputeAlignedRange()
    expected_x = {'A1': TOOLBOX_CENTER_X[0], 'A2': TOOLBOX_CENTER_X[1],
                  'B1': TOOLBOX_CENTER_X[2], 'B2': TOOLBOX_CENTER_X[3]}
    bounds = {}
    for name, center_x in expected_x.items():
        path = f'/World/Toolboxes/ToolBox_{name}'
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsActive() or not UsdPhysics.RigidBodyAPI(prim):
            raise AssertionError(f'missing referenced rigid toolbox {path}')
        if not UsdPhysics.MassAPI(prim) or not prim.GetAttribute('toolbox:graspSide'):
            raise AssertionError(f'missing source physics/grasp metadata {path}')
        if prim.GetAttribute('toolbox:graspSide').Get() != 'positiveY_robot_facing':
            raise AssertionError(f'wrong grasp side for {path}')
        if not prim.GetPrimStack() or not any('Toolbox_' in str(spec.layer.identifier)
                                             for spec in prim.GetPrimStack()):
            raise AssertionError(f'{path} is not composed from a toolbox USD reference')
        for handle_name in ('HandlePost_0', 'HandlePost_2', 'GripBar'):
            if not stage.GetPrimAtPath(f'{path}/{handle_name}'):
                raise AssertionError(f'missing actual source handle {path}/{handle_name}')
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if (box.GetMin()[0] < table.GetMin()[0] or box.GetMax()[0] > table.GetMax()[0]
                or box.GetMin()[1] < table.GetMin()[1] or box.GetMax()[1] > table.GetMax()[1]
                or box.GetMin()[2] < table.GetMax()[2] - .001):
            raise AssertionError(f'toolbox is outside/on wrong surface of table: {path}')
        bounds[name] = (float(box.GetMin()[0]), float(box.GetMax()[0]))
        if abs(center_x - .5 * (bounds[name][0] + bounds[name][1])) > .03:
            raise AssertionError(f'unexpected x center on {path}: {bounds[name]}')
        if (box.GetMax()[0] - box.GetMin()[0]) <= (box.GetMax()[1] - box.GetMin()[1]):
            raise AssertionError(f'long face is not aligned toward the +Y robot approach: {path}')
    ordered = [bounds[k] for k in ('A1', 'A2', 'B1', 'B2')]
    gaps = [ordered[i + 1][0] - ordered[i][1] for i in range(3)]
    if min(gaps) < .60:
        raise AssertionError(f'toolboxes are too close: gaps={gaps}')
    for old in ('Tool0', 'Tool1', 'Tool2'):
        prim = stage.GetPrimAtPath(f'/World/ToolTable/{old}')
        if prim and prim.IsActive():
            raise AssertionError(f'table placeholder still visible: {prim.GetPath()}')
    return count, gaps


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=Path, default=DEFAULT_SCENE)
    parser.add_argument('--apply', action='store_true', help='save the scene changes in place')
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(args.scene))
    if not stage:
        raise RuntimeError(f'cannot open USD: {args.scene}')
    if args.apply:
        removed, visible, rack_delta_y = modify(stage)
    else:
        removed, visible, rack_delta_y = 0, 0, 0.0
    count, gaps = validate(stage)
    if args.apply and not stage.GetRootLayer().Save():
        raise RuntimeError(f'failed to save USD: {args.scene}')
    print(f'PASS scene={args.scene}')
    print(f'middle boxes disabled={removed}; remaining 0.14m boxes using Ampoule shape={count}')
    print(f'referenced toolbox assets=A1,A2 from Toolbox_A_Gripper.usda; B1,B2 from Toolbox_B_Gripper.usda')
    print(f'robot-facing long side=+Y; inter-box gaps_m={[round(g, 3) for g in gaps]}')
    print(f'rack moved_y_m={rack_delta_y:.4f}; rear edge flush with WallTop inner face')
    print(f'saved={args.apply}')


if __name__ == '__main__':
    main()
