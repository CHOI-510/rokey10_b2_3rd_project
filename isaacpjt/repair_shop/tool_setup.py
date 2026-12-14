"""Add coordinate-addressable tools to the shared ToolTable without editing its USD."""
import math
import os

from pxr import Gf, Sdf, Usd, UsdGeom

HERE = os.path.dirname(os.path.abspath(__file__))


def spawn_tool_layout(stage, layout):
    """Reference configured tools into the session layer and hide table placeholders."""
    root_path = Sdf.Path(layout.get('root', '/World/items'))
    if stage.GetPrimAtPath(root_path):
        raise RuntimeError(f'tool layout already exists: {root_path}')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for placeholder in layout.get('hide_prims', []):
            prim = stage.GetPrimAtPath(placeholder)
            if not prim or not prim.IsValid():
                raise ValueError(f'missing tool-table placeholder {placeholder}')
            prim.SetActive(False)

        UsdGeom.Xform.Define(stage, root_path)
        for item in layout.get('items', []):
            name = item['name']
            item_path = root_path.AppendChild(name)
            asset = item['usd']
            asset_path = asset if os.path.isabs(asset) else os.path.normpath(os.path.join(HERE, asset))
            if not os.path.isfile(asset_path):
                raise FileNotFoundError(asset_path)
            prim = UsdGeom.Xform.Define(stage, item_path).GetPrim()
            prim.GetReferences().AddReference(asset_path)
            pose = item['pose']
            xform = UsdGeom.Xformable(prim)
            xform.AddTranslateOp().Set(Gf.Vec3d(*map(float, pose[:3])))
            yaw = float(pose[3]) * 0.5 * math.pi / 180.0
            xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
                Gf.Quatd(math.cos(yaw), Gf.Vec3d(0.0, 0.0, math.sin(yaw))))
            target = UsdGeom.Xform.Define(stage, item_path.AppendChild('PickTarget'))
            offset = item.get('pick_offset', [0.0, 0.0, 0.0])
            target.AddTranslateOp().Set(Gf.Vec3d(*map(float, offset)))
    print(f'[spawn] ToolTable 도구 {len(layout.get("items", []))}개 · 원본 USD 보존', flush=True)
