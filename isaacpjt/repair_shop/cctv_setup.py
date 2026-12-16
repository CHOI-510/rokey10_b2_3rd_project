"""Create fixed CCTV USD cameras and ROS 2 RGB publishers in the loaded stage."""
from __future__ import annotations

import math


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    if n < 1e-8:
        raise ValueError('CCTV position and target must differ')
    return tuple(x / n for x in v)


def _quat_from_columns(x_axis, y_axis, z_axis):
    """Return a scalar-first quaternion for a rotation matrix given by columns."""
    m00, m01, m02 = x_axis[0], y_axis[0], z_axis[0]
    m10, m11, m12 = x_axis[1], y_axis[1], z_axis[1]
    m20, m21, m22 = x_axis[2], y_axis[2], z_axis[2]
    trace = m00 + m11 + m22
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        return (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    if m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        return ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    if m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        return ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    s = math.sqrt(1.0 + m22 - m00 - m11) * 2
    return ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)


def _quat_aim(position, target):
    """Return (world-camera, USD) WXYZ quaternions aimed at target.

    Isaac's Camera.set_world_pose defaults to its world camera axes (+X forward,
    +Z up), while a USD Camera renders along local -Z. Passing a USD quaternion
    to that API rotates the camera toward the wrong axis.
    """
    f = _unit(tuple(target[i] - position[i] for i in range(3)))
    up_ref = (0.0, 0.0, 1.0)
    left = (up_ref[1] * f[2] - up_ref[2] * f[1],
            up_ref[2] * f[0] - up_ref[0] * f[2],
            up_ref[0] * f[1] - up_ref[1] * f[0])
    if sum(v * v for v in left) < 1e-8:
        up_ref = (0.0, 1.0, 0.0)
        left = (up_ref[1] * f[2] - up_ref[2] * f[1],
                up_ref[2] * f[0] - up_ref[0] * f[2],
                up_ref[0] * f[1] - up_ref[1] * f[0])
    left = _unit(left)
    up = (f[1] * left[2] - f[2] * left[1],
          f[2] * left[0] - f[0] * left[2],
          f[0] * left[1] - f[1] * left[0])

    # Camera API world axes are +X forward, +Y left, +Z up.
    world_q = _quat_from_columns(f, left, up)
    # Its conversion to USD axes yields +X right, +Y up, -Z forward.
    usd_q = _quat_from_columns(tuple(-v for v in left), up, tuple(-v for v in f))
    return world_q, usd_q


def install_cctv(config, fps_override=None):
    """Author Camera and small housing prims; attach Replicator ROS publishers."""
    import numpy as np
    import carb
    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.syntheticdata as syntheticdata
    import omni.syntheticdata._syntheticdata as sd
    from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats
    from isaacsim.sensors.camera import Camera
    from pxr import Gf, UsdGeom

    width, height = (int(v) for v in config.get('resolution', (640, 360)))
    fps = int(fps_override or config.get('fps', 10))
    if (width, height) != (640, 360):
        raise ValueError('CCTV output resolution must remain 640x360')
    if fps != 10:
        raise ValueError('CCTV output rate must remain 10 FPS')
    render_rate = int(carb.settings.get_settings().get('/app/runLoops/main/rateLimitFrequency') or 60)
    frame_step = max(1, round(render_rate / fps))

    stage = __import__('omni.usd', fromlist=['get_context']).get_context().get_stage()
    items = list(config.get('cameras', []))
    expected_ids = {'CCTV_01', 'CCTV_02', 'CCTV_03', 'CCTV_04'}
    if {str(item.get('id')) for item in items} != expected_ids or len(items) != 4:
        raise ValueError('cctv.yaml must define CCTV_01 through CCTV_04 exactly once')
    root = UsdGeom.Xform.Define(stage, '/World/CCTV')
    writers = []
    sensors = []
    rgb_rendervar = syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)

    for item in items:
        camera_id = str(item['id'])
        position = tuple(float(v) for v in item['position_xyz'])
        target = tuple(float(v) for v in item['target_xyz'])
        rotation = item.get('rotation_euler_deg')
        if rotation is None:
            orientation, housing_orientation = _quat_aim(position, target)
            orientation = np.asarray(orientation, dtype=float)
            housing_orientation = np.asarray(housing_orientation, dtype=float)
        else:
            orientation = euler_angles_to_quats(np.asarray(rotation, dtype=float), degrees=True)
        cam_path = f'/World/CCTV/{camera_id}/Camera'
        camera_sensor = Camera(prim_path=cam_path, position=np.asarray(position), orientation=orientation,
                               frequency=render_rate, resolution=(width, height), name=camera_id)
        camera_sensor.initialize(attach_rgb_annotator=False)
        sensors.append(camera_sensor)
        if rotation is not None:
            _, housing_orientation = camera_sensor.get_world_pose(camera_axes='usd')
        prim = stage.GetPrimAtPath(cam_path)
        camera_geom = UsdGeom.Camera(prim)
        hfov = float(item.get('hfov_deg', 100.0))
        if not 50.0 <= hfov <= 140.0:
            raise ValueError(f'{camera_id}: hfov_deg must be between 50 and 140')
        aperture = float(camera_geom.GetHorizontalApertureAttr().Get() or 20.955)
        camera_geom.GetFocalLengthAttr().Set(aperture / (2.0 * math.tan(math.radians(hfov) / 2.0)))

        # Fixed housing and wall mount; neither prim has a collision API.
        housing = UsdGeom.Cube.Define(stage, f'/World/CCTV/{camera_id}/Housing')
        housing.CreateSizeAttr(1.0)
        housing.GetDisplayColorAttr().Set([Gf.Vec3f(0.12, 0.16, 0.21)])
        housing_xf = UsdGeom.Xformable(housing.GetPrim())
        aim = _unit(tuple(target[i] - position[i] for i in range(3)))
        housing_pos = tuple(position[i] - aim[i] * 0.14 for i in range(3))
        housing_xf.AddTranslateOp().Set(Gf.Vec3d(*housing_pos))
        if len(orientation) == 4:
            q = Gf.Quatf(float(housing_orientation[0]),
                         Gf.Vec3f(*(float(v) for v in housing_orientation[1:])))
            housing_xf.AddOrientOp().Set(q)
        housing_xf.AddScaleOp().Set(Gf.Vec3f(0.18, 0.12, 0.09))
        mount = UsdGeom.Cylinder.Define(stage, f'/World/CCTV/{camera_id}/WallMount')
        mount.CreateRadiusAttr(0.035)
        mount.CreateHeightAttr(0.22)
        mount.CreateAxisAttr(UsdGeom.Tokens.z)
        mount.GetDisplayColorAttr().Set([Gf.Vec3f(0.35, 0.38, 0.42)])
        mount_xf = UsdGeom.Xformable(mount.GetPrim())
        mount_xf.AddTranslateOp().Set(Gf.Vec3d(position[0], position[1], position[2] + 0.11))

        render_product = camera_sensor._render_product_path
        writer = rep.writers.get(rgb_rendervar + 'ROS2PublishImage')
        writer.initialize(frameId=f'{camera_id.lower()}_optical_frame', nodeNamespace='',
                          queueSize=1, topicName=str(item['topic']))
        writer.attach([render_product])
        gate_path = syntheticdata.SyntheticData._get_node_path(
            rgb_rendervar + 'IsaacSimulationGate', render_product)
        og.Controller.attribute(gate_path + '.inputs:step').set(frame_step)
        writers.append(writer)

    class CCTVResources:
        def close(self):
            for writer in writers:
                try:
                    writer.detach()
                except Exception:
                    pass
            for sensor in sensors:
                try:
                    sensor.destroy()
                except Exception:
                    pass
    print(f'[cctv] installed {len(writers)} cameras: 640x360 RGB @ 10 FPS', flush=True)
    return CCTVResources()
