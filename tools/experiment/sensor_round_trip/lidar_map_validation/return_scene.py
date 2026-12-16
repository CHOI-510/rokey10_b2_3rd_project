"""Create a test-only USD overlay that starts Robot1 at lift_1_wait."""
import math
from pathlib import Path
import sys

from pxr import Gf, Sdf, Usd, UsdGeom
import yaml


def main():
    run = Path(sys.argv[1]).resolve()
    repo = Path(__file__).resolve().parents[4]
    sim = repo / "isaacpjt/repair_shop"
    sys.path.insert(0, str(sim))
    from shop_config import scene_path
    from unified_env import ensure_front_arm_usd

    cfg = yaml.safe_load((sim / "sim_config.yaml").read_text())
    start = yaml.safe_load((run / "return-config/locations.yaml").read_text())["locations"]["lift_1_wait"]
    source = ensure_front_arm_usd(
        str(scene_path(cfg)), versioned=True, arm_forward=cfg["unified_env"]["arm_forward_m"]
    )
    layer = Sdf.Layer.CreateNew(str(run / "return_front_arm.usd"))
    layer.subLayerPaths = [source]
    stage = Usd.Stage.Open(layer)
    robot = UsdGeom.Xformable(stage.GetPrimAtPath("/World/robot1"))
    chassis = UsdGeom.Xformable(stage.GetPrimAtPath("/World/robot1/chassis_link"))
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    root_world = cache.GetLocalToWorldTransform(robot.GetPrim())
    chassis_world = cache.GetLocalToWorldTransform(chassis.GetPrim())
    desired = Gf.Matrix4d(
        Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(start["yaw"])),
        Gf.Vec3d(start["x"], start["y"], chassis_world.ExtractTranslation()[2]),
    )
    reset_stack = robot.GetResetXformStack()
    target = root_world * chassis_world.GetInverse() * desired
    if not reset_stack:
        target *= cache.GetLocalToWorldTransform(robot.GetPrim().GetParent()).GetInverse()
    robot.MakeMatrixXform().Set(target)
    robot.SetResetXformStack(reset_stack)
    layer.Save()


if __name__ == "__main__":
    main()
