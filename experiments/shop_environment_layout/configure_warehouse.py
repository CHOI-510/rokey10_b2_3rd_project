#!/usr/bin/env python3
"""Resize the large warehouse rack and remove its transfer table."""
from pathlib import Path
import argparse

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd'
SHELF = '/World/LargeWarehouse'
BAYS_Y = (2.5, 6.0, 9.5)
RACK_X_CENTER = -19.74  # 0.52 m deep rack: rear edge touches WallLeft inner face at x=-20.0
GAP_Y = 0.15
S_SIZE = (0.24, 0.18, 0.15)
L_SIZE = (0.34, 0.26, 0.30)
BOX_COLORS = {'L': Gf.Vec3f(0.16, 0.36, 0.82), 'S': Gf.Vec3f(0.96, 0.58, 0.10)}
PARTS_RACK_X = -15.0  # move 4 m farther in -X from its prior x=-11m position


def ensure_ops(prim):
    xform = UsdGeom.Xformable(prim)
    ops = {op.GetOpName(): op for op in xform.GetOrderedXformOps()}
    translate = ops.get('xformOp:translate') or xform.AddTranslateOp()
    scale = ops.get('xformOp:scale') or xform.AddScaleOp()
    return translate, scale


def define_box_material(stage, kind):
    looks = stage.GetPrimAtPath('/World/Looks')
    if not looks:
        stage.DefinePrim('/World/Looks', 'Scope')
    material = UsdShade.Material.Define(stage, f'/World/Looks/StockBoxMaterial_{kind}')
    shader = UsdShade.Shader.Define(stage, f'/World/Looks/StockBoxMaterial_{kind}/PreviewSurface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(BOX_COLORS[kind])
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.68)
    shader.CreateOutput('surface', Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return material


def configure(stage, save=False):
    root = stage.GetPrimAtPath(SHELF)
    if not root:
        raise RuntimeError(f'missing shelf {SHELF}')
    root_xform = UsdGeom.Xformable(root)
    root_translate = next((op for op in root_xform.GetOrderedXformOps()
                           if op.GetOpName() == 'xformOp:translate'), None)
    if root_translate is None:
        root_translate = root_xform.AddTranslateOp()
    root_position = root_translate.Get()
    root_translate.Set(Gf.Vec3d(RACK_X_CENTER, root_position[1], root_position[2]))
    parts_rack = stage.GetPrimAtPath('/World/PartsRack')
    if not parts_rack:
        raise RuntimeError('missing bulb-box shelf /World/PartsRack')
    parts_xform = UsdGeom.Xformable(parts_rack)
    parts_translate = next((op for op in parts_xform.GetOrderedXformOps()
                            if op.GetOpName() == 'xformOp:translate'), None)
    if parts_translate is None:
        parts_translate = parts_xform.AddTranslateOp()
    parts_position = parts_translate.Get()
    parts_translate.Set(Gf.Vec3d(PARTS_RACK_X, parts_position[1], parts_position[2]))
    # The stock handoff table is a separate prop with no configured ROS target.
    transfer = stage.GetPrimAtPath('/World/TransferStation')
    if transfer:
        stage.RemovePrim(transfer.GetPath())
    forklift_spawn = stage.GetPrimAtPath('/World/ForkliftSpawn')
    if forklift_spawn:
        stage.RemovePrim(forklift_spawn.GetPath())

    # Keep three bays along the rack width, each with two levels.
    for bay in range(3):
        for level in range(3):
            shelf_path = f'{SHELF}/Shelf_{bay}_{level}'
            prim = stage.GetPrimAtPath(shelf_path)
            if not prim:
                continue
            if level == 2:
                prim.SetActive(False)
                continue
            translate, scale = ensure_ops(prim)
            translate.Set(Gf.Vec3d(0, BAYS_Y[bay] - 6.0, (0.10 if level == 0 else 0.62)))
            scale.Set(Gf.Vec3f(0.52, 2.7, 0.12))

    # Side posts also set the physical footprint and height of the rack.
    for prim in root.GetChildren():
        if prim.GetName().startswith('ForkApproach'):
            stage.RemovePrim(prim.GetPath())
            continue
        if prim.GetName().startswith('Post_'):
            translate, scale = ensure_ops(prim)
            old_translate = translate.Get()
            translate.Set(Gf.Vec3d(old_translate[0], old_translate[1], 0.60))
            scale.Set(Gf.Vec3f(0.52, 0.10, 1.20))

    # Retire the old oversized two-deep pallet cubes.
    for prim in list(stage.Traverse()):
        if prim.GetPath().HasPrefix(Sdf.Path(SHELF)) and prim.GetName().startswith('PalletBox_'):
            prim.SetActive(False)
        if prim.GetPath().HasPrefix(Sdf.Path(SHELF)) and prim.GetName().startswith('StockBox_'):
            stage.RemovePrim(prim.GetPath())

    sizes = []
    materials = {kind: define_box_material(stage, kind) for kind in ('L', 'S')}
    for bay, bay_y in enumerate(BAYS_Y):
        for level in range(2):
            # Keep each size together; 15 cm clear spacing leaves room
            # for a parallel gripper to approach each box without touching its neighbor.
            row = [('L', L_SIZE)] * 3 + [('S', S_SIZE)] * 3
            total_width = sum(size[1] for _, size in row) + GAP_Y * (len(row) - 1)
            cursor = bay_y - total_width / 2.0
            shelf_top = 0.16 if level == 0 else 0.68
            for index, (kind, size) in enumerate(row):
                x_width, y_width, height = size
                center_y = cursor + y_width / 2.0
                cursor += y_width + GAP_Y
                prim_path = f'{SHELF}/StockBox_{bay}_{level}_{index}_{kind}'
                cube = UsdGeom.Cube.Define(stage, prim_path)
                cube.CreateSizeAttr(1.0)
                cube.CreateDisplayColorAttr([BOX_COLORS[kind]])
                prim = cube.GetPrim()
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[kind])
                translate, scale = ensure_ops(prim)
                translate.Set(Gf.Vec3d(0, center_y - 6.0, shelf_top + height / 2.0))
                scale.Set(Gf.Vec3f(*size))
                UsdPhysics.CollisionAPI.Apply(prim)
                rigid = UsdPhysics.RigidBodyAPI.Apply(prim)
                rigid.CreateRigidBodyEnabledAttr(True)
                mass = UsdPhysics.MassAPI.Apply(prim)
                mass.CreateMassAttr(5.0 if kind == 'L' else 1.0)
                sizes.append((kind, size, 5.0 if kind == 'L' else 1.0))

    if save:
        if not stage.GetRootLayer().Save():
            raise RuntimeError(f'failed to save {SCENE}')
    return len(sizes)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--apply', action='store_true', help='save changes into the scene')
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(SCENE))
    if not stage:
        raise RuntimeError(f'cannot open {SCENE}')
    count = configure(stage, save=args.apply)
    print(f"{'SAVED' if args.apply else 'CHECK'} {SCENE}")
    print(f'active stock boxes={count} (S=18, L=18); 3 bays x 2 levels x 6 boxes')
    print(f'box sizes S={S_SIZE}m, 1kg; L={L_SIZE}m, 5kg; within-row clear gap={GAP_Y:.2f}m')
    print(f'rack depth=0.52m, rear edge flush with WallLeft at x=-20.0m; rack center x={RACK_X_CENTER}m')
    print('box groups per bay-level=L x3 then S x3; TransferStation and forklift markers removed')
    print(f'box display colors L=blue, S=amber; bulb-box shelf center x={PARTS_RACK_X}m')


if __name__ == '__main__':
    main()
