"""Inspect guide geometry on the real USD stage without starting Isaac Sim."""
import sys
import types
from pathlib import Path

import yaml
from pxr import Usd, UsdGeom, UsdPhysics

root = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(root / 'isaacpjt/repair_shop'))
# The route geometry does not use ROS. Stub only imports needed by equipment_link.
sys.modules['rclpy'] = types.ModuleType('rclpy')
std = types.ModuleType('std_msgs')
msg = types.ModuleType('std_msgs.msg')
msg.String = type('String', (), {})
sys.modules['std_msgs'] = std
sys.modules['std_msgs.msg'] = msg
from vehicle_guides import add_vehicle_guides
from equipment_link import VehicleMotion
from shop_config import asset_path, size_m

cfg = yaml.safe_load((root / 'isaacpjt/repair_shop/sim_config.yaml').read_text())
stage = Usd.Stage.Open(str(asset_path('repair_shop')))
add_vehicle_guides(stage, cfg)
vehicle = VehicleMotion(cfg['equipment']['car_1'])
vehicle.stage = stage
for name in vehicle.route_cfg:
    path = stage.GetPrimAtPath(f'/World/VehicleFloorGuides/{name}')
    assert path and not path.HasAPI(UsdPhysics.CollisionAPI)
    mesh = UsdGeom.Mesh(path)
    vertices = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    route, _ = vehicle._lift_points(name)
    assert len(counts) == 2 * (len(route) - 1)
    assert len(vertices) == 4 * len(counts)
    width = size_m('car')[1]
    edge = vertices[0]
    assert abs(((edge[0] - route[0][0]) ** 2 + (edge[1] - route[0][1]) ** 2) ** .5 - (width / 2 - .08)) < 1e-5
    print(f'{name}: {len(route)} route points, {len(counts)} visual quads, vehicle width {width:.3f} m')
print('PASS: both routes, vehicle-width spacing, no collision API')
