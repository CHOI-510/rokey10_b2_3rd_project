"""Add a stationary Isaac People customer beside the product display."""
import math
import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdSkel, Vt


FALLBACK_ASSET_ROOT = (
    'https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1'
)


def add_customer(stage, config):
    if not config.get('enabled', False):
        return None

    try:
        from isaacsim.core.utils.nucleus import get_assets_root_path

        assets_root = get_assets_root_path() or FALLBACK_ASSET_ROOT
    except Exception:
        assets_root = FALLBACK_ASSET_ROOT
    configured_asset = config['asset_path']
    if '://' in configured_asset or os.path.isabs(configured_asset):
        asset_path = configured_asset
    else:
        asset_path = f"{assets_root.rstrip('/')}/{configured_asset.lstrip('/')}"
    prim_path = config.get('prim', '/World/Customer_F_Business_02')

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        customer = UsdGeom.Xform.Define(stage, prim_path)
        customer.GetPrim().GetReferences().AddReference(asset_path)
        xform = UsdGeom.Xformable(customer)

        position = config.get('position', [15.4, -6.3, 0.125])
        target = config.get('look_at', [12.3, -8.79])
        yaw = math.degrees(math.atan2(float(target[1]) - float(position[1]),
                                      float(target[0]) - float(position[0])))
        yaw += float(config.get('forward_yaw_offset_deg', 180.0))
        ops = {op.GetOpType(): op for op in xform.GetOrderedXformOps()}
        translate = ops.get(UsdGeom.XformOp.TypeTranslate)
        if translate is None:
            translate = xform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        translate.Set(Gf.Vec3d(float(position[0]), float(position[1]), float(position[2])))
        rotate_xyz = ops.get(UsdGeom.XformOp.TypeRotateXYZ)
        rotate_z = ops.get(UsdGeom.XformOp.TypeRotateZ)
        if rotate_xyz is not None:
            rotate_xyz.Set(Gf.Vec3f(0.0, 0.0, yaw))
        elif rotate_z is not None:
            rotate_z.Set(yaw)
        else:
            xform.AddRotateZOp(UsdGeom.XformOp.PrecisionFloat).Set(yaw)
        scale = float(config.get('scale', 0.92))
        scale_op = ops.get(UsdGeom.XformOp.TypeScale)
        if scale_op is None:
            scale_op = xform.AddScaleOp(UsdGeom.XformOp.PrecisionFloat)
        scale_op.Set(Gf.Vec3f(scale, scale, scale))
        _apply_attention_pose(stage, customer.GetPrim())

    print(f'[customer] F_Business_02 placed at {tuple(position)} facing PartsRack', flush=True)
    return customer.GetPrim()


def _apply_attention_pose(stage, customer_prim):
    """Bind a still pose with both arms relaxed down beside the body."""
    skeleton_prim = next((prim for prim in Usd.PrimRange(customer_prim)
                          if prim.IsA(UsdSkel.Skeleton)), None)
    if skeleton_prim is None:
        raise RuntimeError('F_Business_02 has no UsdSkel skeleton')
    skeleton = UsdSkel.Skeleton(skeleton_prim)
    joints = list(skeleton.GetJointsAttr().Get() or [])
    rest = skeleton.GetRestTransformsAttr().Get()
    if not joints or len(rest) != len(joints):
        raise RuntimeError('F_Business_02 skeleton rest pose is incomplete')
    translations, rotations, scales = UsdSkel.DecomposeTransforms(rest)
    translations, rotations, scales = list(translations), list(rotations), list(scales)
    indices = {str(name): index for index, name in enumerate(joints)}

    # In this People rig, the arm bones are horizontal in the rest pose.
    # Opposite local-Z rotations bring both hands down to the sides.
    upperarms = {
        'RL_BoneRoot/Hip/Waist/Spine01/Spine02/L_Clavicle/L_Upperarm': -70.0,
        'RL_BoneRoot/Hip/Waist/Spine01/Spine02/R_Clavicle/R_Upperarm': 70.0,
    }
    for joint, degrees in upperarms.items():
        index = indices.get(joint)
        if index is None:
            raise RuntimeError(f'F_Business_02 missing joint: {joint}')
        half = math.radians(degrees) * 0.5
        delta = Gf.Quatf(math.cos(half), Gf.Vec3f(0.0, 0.0, math.sin(half)))
        rotations[index] = rotations[index] * delta

    animation_path = '/World/OperatorMotions/CustomerAttentionPose'
    animation = UsdSkel.Animation.Define(stage, animation_path)
    animation.CreateJointsAttr().Set(Vt.TokenArray(joints))
    animation.CreateTranslationsAttr().Set(Vt.Vec3fArray(translations))
    animation.CreateRotationsAttr().Set(Vt.QuatfArray(rotations))
    animation.CreateScalesAttr().Set(Vt.Vec3hArray(scales))
    binding = UsdSkel.BindingAPI.Apply(skeleton_prim)
    binding.CreateAnimationSourceRel().SetTargets([Sdf.Path(animation_path)])
