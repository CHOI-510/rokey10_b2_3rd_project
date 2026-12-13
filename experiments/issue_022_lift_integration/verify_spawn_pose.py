#!/usr/bin/env python3
"""Offline USD checks for lift spawn poses; does not start Isaac or PhysX."""
import json
import sys

from pxr import Gf, Usd, UsdGeom, UsdPhysics

sys.path.insert(0, 'isaacpjt/repair_shop')
from lift_setup import spawn_lift


stage = Usd.Stage.Open('isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd')
assert stage, 'integrated environment USD did not open'


def joint_q(joint_path):
    joint = UsdPhysics.PrismaticJoint.Get(stage, joint_path)
    bodies = [stage.GetPrimAtPath(rel.GetTargets()[0])
              for rel in (joint.GetBody0Rel(), joint.GetBody1Rel())]
    cache = UsdGeom.XformCache()
    anchors = [cache.GetLocalToWorldTransform(body).Transform(Gf.Vec3d(pos.Get()))
               for body, pos in zip(bodies, (joint.GetLocalPos0Attr(), joint.GetLocalPos1Attr()))]
    axis = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}[
        joint.GetAxisAttr().Get()]
    axis = Gf.Quatd(joint.GetLocalRot0Attr().Get()).Transform(axis)
    axis = Gf.Transform(cache.GetLocalToWorldTransform(bodies[0])).GetRotation().TransformDir(axis)
    axis.Normalize()
    return Gf.Dot(anchors[1] - anchors[0], axis)


results = {}
for eid, config in (
    ('lift_1', {'station': '/World/Station1', 'car': True, 'car_placeholder': '/World/Car1'}),
    ('lift_2', {'station': '/World/Station2', 'car_placeholder': '/World/Car2'}),
):
    spawned = spawn_lift(stage, eid, config)
    joint_path = spawned['joint']
    joint = UsdPhysics.PrismaticJoint.Get(stage, joint_path)
    drive = UsdPhysics.DriveAPI(joint.GetPrim(), 'linear')
    q = joint_q(joint_path)
    lowered = spawned['heights']['lowered']
    raised = spawned['heights']['raised']
    expected_speed = 0.12
    assert abs(q - lowered) < 1e-4, (eid, q, lowered)
    assert abs(drive.GetTargetPositionAttr().Get() - lowered) < 1e-6
    assert abs(joint.GetLowerLimitAttr().Get() - lowered) < 1e-6
    assert abs(joint.GetUpperLimitAttr().Get() - raised) < 1e-6
    assert abs(spawned['travel_speed'] - expected_speed) < 1e-6
    assert abs(drive.GetStiffnessAttr().Get() - 3_500_000.0) < 1e-3
    assert abs(drive.GetDampingAttr().Get() - 160_000.0) < 1e-3
    results[eid] = {'initial_q_m': q, 'drive_target_m': drive.GetTargetPositionAttr().Get(),
                    'lowered_m': lowered, 'raised_m': raised,
                    'travel_speed_m_s': spawned['travel_speed'],
                    'drive_stiffness': drive.GetStiffnessAttr().Get(),
                    'drive_damping': drive.GetDampingAttr().Get()}

car_path = '/World/Equipment/lift_1/Car'
car = stage.GetPrimAtPath(car_path)
base = '/World/Equipment/lift_1/Lift/car_lift'
cache = UsdGeom.XformCache()
pads = [stage.GetPrimAtPath(f'{base}/car_lift_carriage/LiftPad{i}') for i in range(1, 5)]
pad_tops = [cache.GetLocalToWorldTransform(pad).Transform(
    Gf.Vec3d(0, 0, UsdGeom.Cylinder(pad).GetHeightAttr().Get() / 2))[2] for pad in pads]
assert max(pad_tops) - min(pad_tops) < 1e-4, pad_tops
proxy = stage.GetPrimAtPath(f'{car_path}/LiftUndersideCollider')
proxy_bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']) \
    .ComputeWorldBound(proxy).ComputeAlignedRange()
proxy_bottom = proxy_bounds.GetMin()[2]
assert abs(proxy_bottom - max(pad_tops) - 0.008) < 1e-4, (proxy_bottom, pad_tops)
results['lift_1'].update({'pad_top_spread_m': max(pad_tops) - min(pad_tops),
                          'underside_clearance_m': proxy_bottom - max(pad_tops)})
car_bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']) \
    .ComputeWorldBound(car).ComputeAlignedRange()
assert abs(car_bounds.GetMin()[2] - 0.008) < 1e-4, car_bounds.GetMin()[2]
results['lift_1']['car_tire_bottom_start_m'] = car_bounds.GetMin()[2]
results['lift_1']['car_roof_at_max_m'] = car_bounds.GetMax()[2] + (
    results['lift_1']['raised_m'] - results['lift_1']['lowered_m'])
print(json.dumps(results, indent=2))
