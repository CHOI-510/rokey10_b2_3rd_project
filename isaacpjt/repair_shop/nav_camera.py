"""Publish RGB from the authored chassis D455 without editing the scene asset."""

import math

import carb
import omni.graph.core as og
import omni.usd
from pxr import Gf, Usd, UsdGeom

from shop_config import load_common


_FRONT = "/chassis_link/FrontD455"
_COLOR = "/RSD455/Camera_OmniVision_OV9782_Color"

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


def _publish_rgb(stage, robot, source_scene, source_robot, depth_node=None, *, frame_skip=11):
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

            nav_w, nav_h = (640, 480) if depth_node is not None else (360, 226)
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
                        ("Render.inputs:width", nav_w),
                        ("Render.inputs:height", nav_h),
                        ("RGB.inputs:nodeNamespace", f"/{name}"),
                        ("RGB.inputs:topicName", _IMAGE_SUFFIX),
                        ("RGB.inputs:frameId", "nav_camera_optical_frame"),
                        ("RGB.inputs:type", "rgb"),
                        ("RGB.inputs:frameSkipCount", frame_skip),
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


    if depth_node is not None:
        try:
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                _publish_depth(stage, robot, camera, graph, depth_node, frame_skip=frame_skip)
        except Exception as exc:
            carb.log_warn(f"Front D455 range stream unavailable for {name}: {exc}")


def _publish_depth(stage, robot, camera, graph, node, *, frame_skip=11):
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_msgs.msg import TFMessage

    name = robot["name"]
    keys = og.Controller.Keys
    nodes, values, edges = [], [], []
    for helper, topic in (("Depth", "depth"), ("CameraInfo", "camera_info")):
        node_type = "ROS2CameraHelper" if helper == "Depth" else "ROS2CameraInfoHelper"
        nodes.append((helper, f"isaacsim.ros2.bridge.{node_type}"))
        values.extend((f"{helper}.inputs:{key}", value) for key, value in (
            ("nodeNamespace", f"/{name}"), ("topicName", f"nav_cam/{topic}"),
            ("frameId", "nav_camera_optical_frame"), ("frameSkipCount", frame_skip),
            ("useSystemTime", False), ("resetSimulationTimeOnStop", True),
        ))
        edges.extend([(f"{graph}/Render.outputs:execOut", f"{graph}/{helper}.inputs:execIn"),
                      (f"{graph}/Render.outputs:renderProductPath", f"{graph}/{helper}.inputs:renderProductPath")])
    values.append(("Depth.inputs:type", "depth"))
    og.Controller.edit(graph, {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: edges})

    # USD camera uses -Z forward and +Y up. ROS optical uses +Z forward and +Y down.
    cache = UsdGeom.XformCache()
    chassis = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(robot["prim"] + "/chassis_link"))
    camera_pose = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(camera))
    optical = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180))
    relative = (optical * camera_pose * chassis.GetInverse()).RemoveScaleShear()
    rotation = relative.ExtractRotationQuat()
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = "nav_camera_optical_frame"
    transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = relative.ExtractTranslation()
    transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z = rotation.GetImaginary()
    transform.transform.rotation.w = rotation.GetReal()
    publisher = node.create_publisher(TFMessage, f"/{name}/tf_static",
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher.publish(TFMessage(transforms=[transform]))


class _OnDemandNavRgb:
    """Subscriber-gated Front D455 RGB publisher (pauses Hydra rendering while robot is idle)."""

    def __init__(self, stage, robot, source_scene, source_robot, ros_node, *, rate_hz=4.0, res=(360, 226)):
        import numpy as np
        import omni.replicator.core as rep
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image

        self._np = np
        self._Image = Image
        self.name = robot["name"]
        self.period_sim = 1.0 / max(1.0, float(rate_hz))
        self._last_sim = -1e9
        self._enabled = False

        with Usd.EditContext(stage, stage.GetSessionLayer()):
            restore_front_d455(stage, robot, source_scene, source_robot)
            camera = robot["prim"] + _FRONT + _COLOR
            if not UsdGeom.Camera.Get(stage, camera):
                raise RuntimeError(f"Front D455 color prim is unavailable at {camera}")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.pub = ros_node.create_publisher(Image, f"/{self.name}/{_IMAGE_SUFFIX}", qos)
        self._rp = rep.create.render_product(camera, res)
        self._ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self._ann.attach(self._rp)
        self._set_enabled(False)

    def _set_enabled(self, flag: bool):
        try:
            self._rp.hydra_texture.set_updates_enabled(bool(flag))
            self._enabled = bool(flag)
        except Exception:
            pass

    def step(self, sim_time, *, rendered: bool):
        want = self.pub.get_subscription_count() > 0
        if want != self._enabled:
            self._set_enabled(want)
            if want:
                return
        if not want or not rendered or sim_time is None:
            return
        if sim_time >= self._last_sim and (sim_time - self._last_sim) < self.period_sim:
            return
        raw = self._ann.get_data()
        if raw is None:
            return
        arr = self._np.asarray(raw)
        if arr.ndim != 3 or arr.shape[2] < 3 or arr.size == 0:
            return
        rgb = self._np.ascontiguousarray(arr[:, :, :3], dtype=self._np.uint8)
        h, w = rgb.shape[:2]
        sec = int(max(0.0, float(sim_time)))
        nsec = int((max(0.0, float(sim_time)) - sec) * 1e9)
        msg = self._Image()
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nsec
        msg.header.frame_id = "nav_camera_optical_frame"
        msg.height, msg.width = h, w
        msg.encoding, msg.step = "rgb8", w * 3
        msg.data = rgb.tobytes()
        self.pub.publish(msg)
        self._last_sim = float(sim_time)


def enable_rgb(robots, original_config, *, depth_nodes=None, rgb_nodes=None, render_every=1):
    stage = omni.usd.get_context().get_stage()
    from shop_config import scene_path
    rendering_hz = float(original_config['rendering_hz']) / max(1, int(render_every))
    camera_hz = float(original_config.get('nav_camera_rate_hz', 2.5))
    if not math.isfinite(camera_hz) or camera_hz <= 0:
        raise ValueError('nav_camera_rate_hz must be finite and positive')
    frame_skip = max(0, math.ceil(rendering_hz / camera_hz) - 1)
    source_scene = str(scene_path(original_config))
    source_robot = next(
        robot["prim"] for robot in original_config["robots"] if robot["name"] == "robot1"
    )
    bridges = []
    for robot in robots:
        try:
            if depth_nodes is None and rgb_nodes is not None and robot["name"] in rgb_nodes:
                bridges.append(_OnDemandNavRgb(
                    stage, robot, source_scene, source_robot, rgb_nodes[robot["name"]],
                    rate_hz=max(camera_hz, 4.0),
                ))
                continue
            depth_node = None if depth_nodes is None else depth_nodes.get(robot["name"])
            if depth_nodes is not None and depth_node is None:
                carb.log_warn(f"Front D455 RGB-D unavailable for {robot['name']}: missing ROS node for optical TF")
            _publish_rgb(stage, robot, source_scene, source_robot, depth_node, frame_skip=frame_skip)
        except Exception as exc:
            carb.log_warn(f"Front camera unavailable for {robot['name']}: {exc}")
    return bridges
