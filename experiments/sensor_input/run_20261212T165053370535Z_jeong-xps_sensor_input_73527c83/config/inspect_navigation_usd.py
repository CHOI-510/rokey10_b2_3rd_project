"""Inspect the authored navigation USD without starting Isaac Sim."""
import json
import math
from pathlib import Path
import sys

from pxr import Gf, Usd, UsdGeom, UsdPhysics


def main(path):
    stage = Usd.Stage.Open(str(path))
    cache = UsdGeom.XformCache()
    graph = stage.GetPrimAtPath("/World/Robot1ROS2")
    actuation = graph.GetChild("Actuation")
    root_path, = actuation.GetRelationship("inputs:targetPrim").GetTargets()
    root = stage.GetPrimAtPath(root_path)
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    wheels = []
    for index, name in enumerate(actuation.GetAttribute("inputs:jointNames").Get()):
        robot = root.GetParent()
        joint = UsdPhysics.RevoluteJoint(robot.GetChild("joints").GetChild(name))
        body_path, = joint.GetBody1Rel().GetTargets()
        body = stage.GetPrimAtPath(body_path)
        center = cache.GetLocalToWorldTransform(body).ExtractTranslation()
        relative = cache.GetLocalToWorldTransform(root).GetInverse().Transform(center)
        roller = robot.GetChild("Rollers").GetChild(f"{name}_00")
        pivot = UsdPhysics.RevoluteJoint(roller.GetParent().GetChild(f"{name}_00_Pivot"))
        collider = UsdGeom.Mesh(roller.GetChild("Collider"))
        world = cache.GetLocalToWorldTransform(collider.GetPrim())
        wheel_inverse = cache.GetLocalToWorldTransform(body).GetInverse()
        vertices = [wheel_inverse.Transform(world.Transform(point))
                    for point in collider.GetPointsAttr().Get()]
        node = graph.GetChild(f"Wheel{index}")
        coefficients = node.GetAttribute("inputs:b")
        row = coefficients.Get()
        wheels.append(dict(name=name, center_m=[meters * v for v in relative],
                           axis=str(joint.GetAxisAttr().Get()),
                           local_rotation=str(joint.GetLocalRot0Attr().Get()),
                           roller_axis=str(pivot.GetLocalRot0Attr().Get().Transform(Gf.Vec3f(1., 0., 0.))),
                           roller_00_radial_extent_m=meters * max(
                               math.hypot(v[0], v[2]) for v in vertices),
                           drive_row=list(row) if row is not None else None,
                           drive_row_connections=list(map(str, coefficients.GetConnections()))))
    print(json.dumps(dict(meters_per_unit=meters, up_axis=str(UsdGeom.GetStageUpAxis(stage)),
                          articulation_root=str(root_path), wheels=wheels), indent=2))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
