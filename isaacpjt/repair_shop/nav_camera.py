"""Publish RGB from the authored chassis D455 without editing the scene asset."""

from pathlib import Path

import carb
import omni.graph.core as og
import omni.usd
from pxr import Usd, UsdGeom


_FRONT = "/chassis_link/FrontD455"
_COLOR = "/RSD455/Camera_OmniVision_OV9782_Color"


from shop_config import load_common

_IMAGE_SUFFIX = load_common('vision/streams.yaml')['navigation']['image_suffix']


def restore_front_d455(stage, robot, source_scene, source_robot):
    """Restore the original fixed camera after deriving the wrist-camera scene."""
    mount = robot['prim'] + _FRONT
    if stage.GetPrimAtPath(mount):
        return False
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        prim = stage.OverridePrim(mount)
        prim.GetReferences().AddReference(source_scene, source_robot + _FRONT)
    return True


def _publish_rgb(stage, robot, source_scene, source_robot):
    name = robot["name"]
    mount = robot["prim"] + _FRONT
    camera = mount + _COLOR
    graph = f"/RepairNavCamera_{name}"
    if stage.GetPrimAtPath(graph):
        return

    # The derived arm scene relocates this authored subtree to the wrist.
    # Reference the original chassis subtree at its authored mount only if absent.
    restored = False
    try:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            restored = restore_front_d455(stage, robot, source_scene, source_robot)
            if not UsdGeom.Camera.Get(stage, camera):
                raise RuntimeError(f"Front D455 color prim is unavailable at {camera}")

            keys = og.Controller.Keys
            og.Controller.edit(
                {"graph_path": graph, "evaluator_name": "execution"},
                {
                    keys.CREATE_NODES: [
                        ("Tick", "omni.graph.action.OnPlaybackTick"),
                        ("Render", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                        ("RGB", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ],
                    keys.SET_VALUES: [
                        ("Render.inputs:cameraPrim", camera),
                        ("Render.inputs:width", 640),
                        ("Render.inputs:height", 480),
                        ("RGB.inputs:nodeNamespace", f"/{name}"),
                        ("RGB.inputs:topicName", _IMAGE_SUFFIX),
                        ("RGB.inputs:frameId", "nav_camera_optical_frame"),
                        ("RGB.inputs:type", "rgb"),
                        ("RGB.inputs:frameSkipCount", 11),
                        ("RGB.inputs:useSystemTime", False),
                        ("RGB.inputs:resetSimulationTimeOnStop", True),
                    ],
                    keys.CONNECT: [
                        ("Tick.outputs:tick", "Render.inputs:execIn"),
                        ("Render.outputs:execOut", "RGB.inputs:execIn"),
                        ("Render.outputs:renderProductPath", "RGB.inputs:renderProductPath"),
                    ],
                },
            )
    except Exception:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            if stage.GetPrimAtPath(graph):
                stage.RemovePrim(graph)
            if restored:
                stage.RemovePrim(mount)
        raise
    carb.log_info(f"Front D455 RGB publishing configured on /{name}/{_IMAGE_SUFFIX}")


def enable_rgb(robots, original_config):
    stage = omni.usd.get_context().get_stage()
    from shop_config import scene_path
    source_scene = str(scene_path(original_config))
    source_robot = next(
        robot["prim"] for robot in original_config["robots"] if robot["name"] == "robot1"
    )
    for robot in robots:
        try:
            _publish_rgb(stage, robot, source_scene, source_robot)
        except Exception as exc:
            carb.log_warn(f"Front camera unavailable for {robot['name']}: {exc}")
