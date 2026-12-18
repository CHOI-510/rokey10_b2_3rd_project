import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


def test_seated_body_stays_valid_through_chassis_rotation(monkeypatch):
    path = Path(__file__).resolve().parents[1] / 'arm_link.py'
    monkeypatch.syspath_prepend(str(path.parent))
    spec = importlib.util.spec_from_file_location('test_arm_link', path)
    arm = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(arm)

    slot_position = np.array([2., 3., .4])
    slot_orientation = np.array([2**-.5, 0., 0., 2**-.5])
    offset = np.array([.1, 0., 0.])
    body_position = slot_position + arm.q_rot(slot_orientation, offset)
    poses = {'slot': (slot_position, slot_orientation), 'body': (body_position, slot_orientation)}
    monkeypatch.setattr(arm, 'world_pose', poses.get)
    cfg = {'base_tray_slots': {'toolbox_A': 'slot'}}
    load = {'item_id': 'toolbox_A', 'item_rb': 'body', 'in_base_tray': True,
            'toolbox_slot_body_offset': offset, 'toolbox_slot_orientation': np.array([1., 0., 0., 0.])}

    assert arm.toolbox_slot_seated(cfg, load)
    poses['body'] = body_position + np.array([.016, 0., 0.]), slot_orientation
    assert not arm.toolbox_slot_seated(cfg, load)


@pytest.mark.parametrize(
    ('payload_dist', 'external_dist', 'expected'),
    [
        (0.35, 0.75, 0.75),   # In-footprint payload (<= 0.52 m) ignored; external obstacle seen
        (0.50, 0.85, 0.85),   # Near footprint edge payload ignored; external obstacle seen
        (0.58, 0.85, 0.58),   # Overhanging object outside footprint (> 0.52 m) reported
    ],
)
def test_in_footprint_returns_are_filtered_while_external_hits_pass(
        monkeypatch, payload_dist, external_dist, expected):
    def scan():
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))

    stubs = {
        'omni.physx': SimpleNamespace(get_physx_scene_query_interface=lambda: None),
        'pxr': SimpleNamespace(Gf=SimpleNamespace(Vec3f=lambda *coords: np.array(coords))),
        'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=None),
        'sensor_msgs.msg': SimpleNamespace(LaserScan=scan),
        'arm_link': SimpleNamespace(
            _live_mesh_points_world=lambda path: np.zeros((0, 3)),
            q_rot=lambda q, vector: np.array(vector),
            toolbox_slot_seated=lambda cfg, load: True,
            world_pose=lambda path: (np.zeros(3), None),
        ),
        'shop_config': SimpleNamespace(load_common=lambda path: {
            'footprint_m': [[0.52, 0.42], [0.52, -0.42], [-0.52, -0.42], [-0.52, 0.42]],
        }),
    }
    for name, stub in stubs.items():
        monkeypatch.setitem(sys.modules, name, stub)
    path = Path(__file__).resolve().parents[1] / 'physics_lidar.py'
    monkeypatch.syspath_prepend(str(path.parent))
    spec = importlib.util.spec_from_file_location('payload_lidar_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    lidar = module.PhysicsLidar.__new__(module.PhysicsLidar)
    lidar.arm, lidar.root, lidar.chassis, lidar.sensor = None, '/World/robot3', 'base', 'sensor'
    lidar.frame, lidar.noise_sigma = 'laser', 0.0
    lidar.next_scan = lidar.previous_time = 0
    lidar.footprint = np.array(stubs['shop_config'].load_common('')['footprint_m'])
    frames = []
    lidar.publisher = SimpleNamespace(publish=frames.append)
    lidar.DIRECTIONS = [(1.0, 0.0)]

    def raycast_all(origin, direction, limit, record):
        assert record(SimpleNamespace(rigid_body='/World/LargeWarehouse/StockBox_1_1_1_L', distance=payload_dist))
        assert record(SimpleNamespace(rigid_body='/World/rack', distance=external_dist))

    lidar.query = SimpleNamespace(raycast_all=raycast_all)
    lidar.step(1.0)
    assert frames[0].ranges == [expected]


def _load_lidar(monkeypatch):
    stubs = {
        'omni.physx': SimpleNamespace(get_physx_scene_query_interface=lambda: None),
        'pxr': SimpleNamespace(Gf=SimpleNamespace(Vec3f=lambda *coords: np.array(coords))),
        'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=None),
        'sensor_msgs.msg': SimpleNamespace(LaserScan=None),
        'arm_link': SimpleNamespace(_live_mesh_points_world=None, q_rot=None,
                                    toolbox_slot_seated=None, world_pose=None),
        'shop_config': SimpleNamespace(load_common=lambda path: {}),
    }
    for name, stub in stubs.items():
        monkeypatch.setitem(sys.modules, name, stub)
    path = Path(__file__).resolve().parents[1] / 'physics_lidar.py'
    monkeypatch.syspath_prepend(str(path.parent))
    spec = importlib.util.spec_from_file_location('exit_lidar_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.PhysicsLidar.__new__(module.PhysicsLidar)


def test_footprint_exit_distance_matches_polygon_test(monkeypatch):
    lidar = _load_lidar(monkeypatch)
    lidar.footprint = np.array([[0.52, 0.42], [0.52, -0.42], [-0.52, -0.42], [-0.52, 0.42]])
    rng = np.random.default_rng(7)
    for origin in ([0.0, 0.0], [0.31, -0.2], [-0.45, 0.38]):
        origin = np.array(origin)
        exits = lidar._footprint_exits(origin)
        assert exits is not None and exits.shape == (lidar.BEAM_COUNT,)
        assert np.all(np.isfinite(exits)) and np.all(exits > 0)
        for index in rng.choice(lidar.BEAM_COUNT, size=60, replace=False):
            beam = np.array(lidar.DIRECTIONS[index])
            for hit_distance in rng.uniform(0.0, 1.5, size=8):
                if abs(hit_distance - exits[index]) < 1e-6:
                    continue
                assert (hit_distance <= exits[index]) == lidar._inside_footprint(origin + hit_distance * beam)


def test_footprint_exit_shortcut_is_refused_outside_its_assumptions(monkeypatch):
    lidar = _load_lidar(monkeypatch)
    lidar.footprint = np.array([[0.52, 0.42], [0.52, -0.42], [-0.52, -0.42], [-0.52, 0.42]])
    assert lidar._footprint_exits(np.array([0.9, 0.0])) is None       # sensor outside the footprint
    assert lidar._footprint_exits(np.array([0.52, 0.0])) is None      # sensor on the boundary
    lidar.footprint = np.array([[0.5, 0.4], [0.1, 0.0], [0.5, -0.4], [-0.5, -0.4], [-0.5, 0.4]])
    assert lidar._footprint_exits(np.array([-0.2, 0.0])) is None      # concave footprint
