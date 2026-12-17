import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.mark.parametrize(
    ('stowed', 'seated', 'extent', 'body', 'batch', 'distance'),
    [
        (True, True, 0.4, '/World/toolbox_A', False, 0.5),
        (True, True, 0.4, '/World/toolbox_A', True, 0.5),
        (False, True, 0.4, '/World/toolbox_A', False, 0.3),
        (True, False, 0.4, '/World/toolbox_A', False, 0.3),
        (True, True, 0.6, '/World/toolbox_A', False, 0.3),
        (True, True, 0.4, '/World/other/toolbox_A', False, 0.3),
    ],
)
def test_only_verified_in_footprint_load_is_a_self_return(
        monkeypatch, stowed, seated, extent, body, batch, distance):
    def scan():
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))

    shape = np.array([[0.2, -0.1, 0.6], [extent, 0.1, 0.6]])
    stubs = {
        'omni.physx': SimpleNamespace(get_physx_scene_query_interface=lambda: None),
        'pxr': SimpleNamespace(Gf=SimpleNamespace(Vec3f=lambda *coords: np.array(coords))),
        'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=None),
        'sensor_msgs.msg': SimpleNamespace(LaserScan=scan),
        'arm_link': SimpleNamespace(
            _live_mesh_points_world=lambda path: shape,
            q_rot=lambda q, vector: np.array(vector),
            toolbox_slot_seated=lambda cfg, load: seated,
            world_pose=lambda path: (np.zeros(3), None),
        ),
        'shop_config': SimpleNamespace(load_common=lambda path: {
            'footprint_m': [[0.52, 0.42], [0.52, -0.42], [-0.52, -0.42], [-0.52, 0.42]],
        }),
    }
    for name, stub in stubs.items():
        monkeypatch.setitem(sys.modules, name, stub)
    path = Path(__file__).resolve().parents[1] / 'physics_lidar.py'
    spec = importlib.util.spec_from_file_location('payload_lidar_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    load = {'item': '/World/toolbox_A', 'item_rb': '/World/toolbox_A', 'toolbox_slot_center': (0, 0, 0)}
    arm = SimpleNamespace(
        cfg={'tray_profile': 'pocket'}, rcfg={},
        held={} if batch else load, toolbox_slots={'toolbox_A': load} if batch else {},
        readiness=lambda: {'stowed': stowed},
    )
    frames = []
    lidar = module.PhysicsLidar.__new__(module.PhysicsLidar)
    lidar.arm, lidar.root, lidar.chassis, lidar.sensor = arm, '/World/robot1', 'base', 'sensor'
    lidar.frame, lidar.noise_sigma = 'laser', 0.0
    lidar.next_scan = lidar.previous_time = 0
    lidar.footprint = np.array(stubs['shop_config'].load_common('')['footprint_m'])
    lidar.publisher = SimpleNamespace(publish=frames.append)
    lidar.DIRECTIONS = [(1.0, 0.0)]

    def raycast_all(origin, direction, limit, record):
        assert record(SimpleNamespace(rigid_body=body, distance=0.3))
        assert record(SimpleNamespace(rigid_body='/World/rack', distance=0.5))

    lidar.query = SimpleNamespace(raycast_all=raycast_all)
    lidar.step(1.0)
    assert frames[0].ranges == [distance]
