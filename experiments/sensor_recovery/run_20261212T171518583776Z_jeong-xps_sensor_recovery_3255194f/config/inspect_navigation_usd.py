"""Inspect the authored navigation USD without starting Isaac Sim."""
import argparse
import json
import math
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics


def radial_extent(mesh, cache, wheel_inverse, axis_index):
    world = cache.GetLocalToWorldTransform(mesh.GetPrim())
    radial_axes = [index for index in range(3) if index != axis_index]
    vertices = (wheel_inverse.Transform(world.Transform(point))
                for point in mesh.GetPointsAttr().Get())
    return max((math.hypot(*(vertex[index] for index in radial_axes))
                for vertex in vertices), default=0.)


def inspect(stage, graph_path, runtime=False, config=None):
    import numpy as np

    if not stage:
        raise ValueError("USD stage is unavailable")
    if runtime:
        import omni.graph.core as og
        from isaacsim.core.experimental.prims import Articulation

    if config:
        from repair_navigation.wheel_kinematics import MecanumKinematics, validate_wheel_names

    cache = UsdGeom.XformCache()
    graph = stage.GetPrimAtPath(graph_path)
    actuation = graph.GetChild("Actuation")
    root_path, = actuation.GetRelationship("inputs:targetPrim").GetTargets()
    root = stage.GetPrimAtPath(root_path)
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    if not root.HasAPI(UsdPhysics.ArticulationRootAPI):
        raise ValueError(f"{root_path} is not an Articulation Root")
    actuator_names = list(actuation.GetAttribute("inputs:jointNames").Get())
    wheels = []
    for index, name in enumerate(actuator_names):
        robot = root.GetParent()
        joint = UsdPhysics.RevoluteJoint(robot.GetChild("joints").GetChild(name))
        body_path, = joint.GetBody1Rel().GetTargets()
        body = stage.GetPrimAtPath(body_path)
        center = cache.GetLocalToWorldTransform(body).ExtractTranslation()
        relative = cache.GetLocalToWorldTransform(root).GetInverse().Transform(center)
        roller = robot.GetChild("Rollers").GetChild(f"{name}_00")
        pivot = UsdPhysics.RevoluteJoint(roller.GetParent().GetChild(f"{name}_00_Pivot"))
        collider = UsdGeom.Mesh(roller.GetChild("Collider"))
        wheel_inverse = cache.GetLocalToWorldTransform(body).GetInverse()
        axis = str(joint.GetAxisAttr().Get())
        axis_index = "XYZ".index(axis)
        visual_root = body.GetChild("visuals")
        visual_meshes = [UsdGeom.Mesh(prim) for prim in
                         Usd.PrimRange(visual_root, Usd.TraverseInstanceProxies())
                         if prim.IsA(UsdGeom.Mesh)] if visual_root else []
        roller_meshes = [
            UsdGeom.Mesh(prim.GetChild("Collider")) for prim in roller.GetParent().GetChildren()
            if prim.GetName().startswith(name + "_") and prim.GetChild("Collider")
        ]
        node = graph.GetChild(f"Wheel{index}")
        coefficients = node.GetAttribute("inputs:b")
        row = coefficients.Get()
        runtime_row = None
        if runtime:
            runtime_attr = og.Controller.attribute(f"{node.GetPath()}.inputs:b")
            runtime_row = runtime_attr.get()
        wheel_array = graph.GetChild("WheelSpeeds")
        row_links = (
            wheel_array.GetAttribute(f"inputs:input{index}").GetConnections()
            == [node.GetPath().AppendProperty("outputs:product")]
            and actuation.GetAttribute("inputs:velocityCommand").GetConnections()
            == [wheel_array.GetPath().AppendProperty("outputs:array")]
            and node.GetAttribute("inputs:a").GetConnections()
            == [graph.GetChild("Velocity").GetPath().AppendProperty("outputs:tuple")]
        )
        wheels.append(dict(name=name, joint=str(joint.GetPath()), row_links_verified=row_links,
                           runtime_drive_row=None if runtime_row is None else list(map(float, runtime_row)), center_m=[meters * v for v in relative],
                           axis=str(axis),
                           local_rotation=str(joint.GetLocalRot0Attr().Get()),
                           roller_axis=str(pivot.GetLocalRot0Attr().Get().Transform(Gf.Vec3f(1., 0., 0.))),
                           roller_00_radial_extent_m=meters * radial_extent(
                               collider, cache, wheel_inverse, axis_index),
                           roller_colliders=len(roller_meshes),
                           max_collider_radius_m=max(
                               (meters * radial_extent(mesh, cache, wheel_inverse, axis_index)
                                for mesh in roller_meshes), default=None),
                           visual_references=str(visual_root.GetMetadata("references")) if visual_root else None,
                           max_visual_radius_m=max(
                               (meters * radial_extent(mesh, cache, wheel_inverse, axis_index)
                                for mesh in visual_meshes), default=None),
                           drive_row=list(row) if row is not None else None,
                           drive_row_connections=list(map(str, coefficients.GetConnections()))))
    rows = [wheel["runtime_drive_row" if runtime else "drive_row"] for wheel in wheels]
    result = dict(meters_per_unit=meters, up_axis=str(UsdGeom.GetStageUpAxis(stage)),
                  articulation_root=str(root_path), wheel_order=actuator_names, wheels=wheels,
                  root_sublayers=list(stage.GetRootLayer().subLayerPaths),
                  used_layers=[layer.identifier for layer in stage.GetUsedLayers() if not layer.anonymous],
                  effective_rolling_radius_m=None, configuration_candidate=None)
    topology = all(wheel["row_links_verified"] for wheel in wheels)
    velocity = graph.GetChild("Velocity")
    topology &= all(
        velocity.GetAttribute(f"inputs:{component}").GetConnections()
        == [graph.GetChild(source).GetPath().AppendProperty(f"outputs:{output}")]
        for component, source, output in (("x", "Linear", "x"), ("y", "Linear", "y"),
                                           ("z", "Angular", "z"))
    )
    command = graph.GetChild("Command")
    topology &= command.GetAttribute("inputs:topicName").Get() == "cmd_vel"
    topology &= all(
        graph.GetChild(node).GetAttribute("inputs:tuple").GetConnections()
        == [command.GetPath().AppendProperty(f"outputs:{output}")]
        for node, output in (("Linear", "linearVelocity"), ("Angular", "angularVelocity"))
    )
    result["drive_topology_verified"] = topology
    if len(rows) == 4 and all(row is not None for row in rows):
        matrix = np.asarray(rows, dtype=float)
        if matrix.shape == (4, 3) and np.isfinite(matrix).all():
            result["drive_rank"] = int(np.linalg.matrix_rank(matrix))
            if topology and result["drive_rank"] == 3 and math.isclose(meters, 1.0):
                result["configuration_candidate"] = {
                    "/**": {"ros__parameters": {"wheel_names": actuator_names,
                                                "wheel_rate_matrix": matrix.ravel().tolist()}}}
    if runtime:
        articulation = Articulation(str(root_path))
        dofs = list(articulation.dof_names)
        if any(dofs.count(name) != 1 for name in actuator_names):
            raise ValueError("drive graph names do not identify distinct Articulation DOFs")
        indices = [dofs.index(name) for name in actuator_names]
        result["runtime_position_rad"] = articulation.get_dof_positions(dof_indices=indices).numpy()[0].tolist()
        result["runtime_velocity_rad_s"] = articulation.get_dof_velocities(dof_indices=indices).numpy()[0].tolist()
    if config:
        import yaml

        params = yaml.safe_load(Path(config).read_text())["/**"]["ros__parameters"]
        names = validate_wheel_names(params["wheel_names"])
        kinematics = MecanumKinematics(params["wheel_rate_matrix"])
        if set(names) != set(actuator_names):
            raise ValueError("configured wheel joint set differs from the drive graph")
        ordered = kinematics.matrix[[names.index(name) for name in actuator_names]]
        result["config_matches_drive"] = (bool(np.allclose(ordered, matrix))
                                           if result["configuration_candidate"] else None)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("usd", type=Path)
    parser.add_argument("--graph", default="/World/Robot1ROS2")
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    print(json.dumps(inspect(Usd.Stage.Open(str(args.usd)), args.graph, config=args.config),
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
