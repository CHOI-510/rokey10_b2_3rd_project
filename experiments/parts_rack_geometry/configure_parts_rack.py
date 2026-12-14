"""Resize and arrange the small-parts stock rack in the source shop USD."""
import argparse
import re
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics


SCENE = Path('isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd')
RACK = '/World/PartsRack'
BOX_SIZE_M = 0.14
DEPTH_ROWS = 3
SHELF_COUNT = 4
BOXES_PER_SHELF = 8
BOX_NAME = re.compile(r'^Box_(\d+)_(\d+)(?:_Depth[23])?$')


def xform_ops(prim):
    ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
    translate = next(op for op in ops if op.GetOpType() == UsdGeom.XformOp.TypeTranslate)
    scale = next(op for op in ops if op.GetOpType() == UsdGeom.XformOp.TypeScale)
    return translate, scale


def define_box(stage, path, source_box, position):
    box = UsdGeom.Cube.Get(stage, path)
    if not box:
        box = UsdGeom.Cube.Define(stage, path)
        box.AddTranslateOp()
        box.AddScaleOp()
    box.CreateSizeAttr(1.0)
    translate_op, scale_op = xform_ops(box.GetPrim())
    translate_op.Set(Gf.Vec3d(*position))
    scale_op.Set(Gf.Vec3f(BOX_SIZE_M))
    source_color = UsdGeom.Gprim(source_box).GetDisplayColorPrimvar().Get()
    if source_color:
        UsdGeom.Gprim(box.GetPrim()).CreateDisplayColorPrimvar(UsdGeom.Tokens.constant).Set(source_color)
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    return box.GetPrim()


def configure(stage):
    rack = stage.GetPrimAtPath(RACK)
    if not rack:
        raise RuntimeError(f'missing parts rack {RACK}')

    shelves = []
    for shelf_index in range(SHELF_COUNT):
        shelf_path = f'{RACK}/Shelf{shelf_index}'
        shelf = UsdGeom.Cube.Get(stage, shelf_path)
        if not shelf:
            raise RuntimeError(f'missing shelf {shelf_path}')
        shelf_translate, shelf_scale = xform_ops(shelf.GetPrim())
        center = shelf_translate.Get()
        scale = shelf_scale.Get()
        shelf_depth = BOX_SIZE_M * DEPTH_ROWS
        shelf_scale.Set(Gf.Vec3f(float(scale[0]), shelf_depth, float(scale[2])))
        front_y = float(center[1]) - shelf_depth / 2.0
        shelf_top = float(center[2]) + float(scale[2]) / 2.0
        shelves.append((front_y, shelf_top))

        for slot in range(BOXES_PER_SHELF):
            box_path = f'{RACK}/Box_{shelf_index}_{slot}'
            source = UsdGeom.Cube.Get(stage, box_path)
            if not source:
                raise RuntimeError(f'missing inventory box {box_path}')
            translate_op, scale_op = xform_ops(source.GetPrim())
            old_position = translate_op.Get()
            x = float(old_position[0])
            z = shelf_top + BOX_SIZE_M / 2.0
            for depth_index in range(DEPTH_ROWS):
                y = front_y + BOX_SIZE_M / 2.0 + depth_index * BOX_SIZE_M
                if depth_index == 0:
                    translate_op.Set(Gf.Vec3d(x, y, z))
                    scale_op.Set(Gf.Vec3f(BOX_SIZE_M))
                    source.GetSizeAttr().Set(1.0)
                    UsdPhysics.CollisionAPI.Apply(source.GetPrim())
                else:
                    suffix = f'Depth{depth_index + 1}'
                    define_box(stage, f'{RACK}/Box_{shelf_index}_{slot}_{suffix}',
                               source.GetPrim(), (x, y, z))

    for cap_name in ('End_0', 'End_2'):
        cap = UsdGeom.Cube.Get(stage, f'{RACK}/{cap_name}')
        if not cap:
            raise RuntimeError(f'missing shelf end {cap_name}')
        translate_op, scale_op = xform_ops(cap.GetPrim())
        scale = scale_op.Get()
        scale_op.Set(Gf.Vec3f(float(scale[0]), BOX_SIZE_M * DEPTH_ROWS, float(scale[2])))


def validate(stage):
    if stage.GetPrimAtPath('/World/ForkliftRuntime/forklift'):
        raise AssertionError('forklift is present in the saved scene')
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    boxes = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(RACK)):
        match = BOX_NAME.match(prim.GetName())
        if not match:
            continue
        box = UsdGeom.Cube(prim)
        box_index = tuple(map(int, match.groups()))
        boxes[prim.GetPath()] = (box_index, cache.ComputeWorldBound(prim).ComputeAlignedRange())
        scale = next(op.Get() for op in UsdGeom.Xformable(prim).GetOrderedXformOps()
                     if op.GetOpType() == UsdGeom.XformOp.TypeScale)
        size = float(box.GetSizeAttr().Get())
        dims = tuple(float(v) * size for v in scale)
        if any(abs(v - BOX_SIZE_M) > 1e-5 for v in dims):
            raise AssertionError(f'{prim.GetPath()} size {dims}, expected 0.14m XYZ')
        if not UsdPhysics.CollisionAPI(prim):
            raise AssertionError(f'{prim.GetPath()} is missing CollisionAPI')

    expected = SHELF_COUNT * BOXES_PER_SHELF * DEPTH_ROWS
    if len(boxes) != expected:
        raise AssertionError(f'found {len(boxes)} boxes, expected {expected}')

    for shelf_index in range(SHELF_COUNT):
        shelf = stage.GetPrimAtPath(f'{RACK}/Shelf{shelf_index}')
        shelf_box = cache.ComputeWorldBound(shelf).ComputeAlignedRange()
        if abs(float(shelf_box.GetMax()[1] - shelf_box.GetMin()[1]) - BOX_SIZE_M * DEPTH_ROWS) > 1e-5:
            raise AssertionError(f'Shelf{shelf_index} depth is not 0.42m')
        if abs(float(shelf_box.GetMax()[0] - shelf_box.GetMin()[0]) - 4.0) > 1e-5:
            raise AssertionError(f'Shelf{shelf_index} width changed unexpectedly')
        for slot in range(BOXES_PER_SHELF):
            paths = [f'{RACK}/Box_{shelf_index}_{slot}'] + [
                f'{RACK}/Box_{shelf_index}_{slot}_Depth{depth}' for depth in (2, 3)]
            ranges = [cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
                      for path in paths]
            if abs(float(ranges[0].GetMin()[1] - shelf_box.GetMin()[1])) > 1e-5:
                raise AssertionError(f'{paths[0]} front face is not flush to shelf edge')
            centers = [0.5 * float(r.GetMin()[1] + r.GetMax()[1]) for r in ranges]
            if any(abs(centers[i + 1] - centers[i] - BOX_SIZE_M) > 1e-5 for i in range(2)):
                raise AssertionError(f'{paths} are not arranged in a three-box depth row')
            if any(float(r.GetMax()[1]) > float(shelf_box.GetMax()[1]) + 1e-5 for r in ranges):
                raise AssertionError(f'{paths} exceed shelf depth')
    return len(boxes)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--apply', action='store_true', help='write the new layout into the USD')
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(SCENE))
    if not stage:
        raise RuntimeError(f'cannot open {SCENE}')
    if args.apply:
        configure(stage)
        validate(stage)
        stage.GetRootLayer().Save()
        stage = Usd.Stage.Open(str(SCENE))
    count = validate(stage)
    print(f'PASS PartsRack: {count} boxes; size 0.14 x 0.14 x 0.14 m; '
          f'4 shelves at 0.42 m depth; front rows flush with approach edge; forklift not spawned')


if __name__ == '__main__':
    main()
