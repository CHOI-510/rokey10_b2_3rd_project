#!/usr/bin/env python3
"""Offline placement check against the integrated USD; does not start SimulationApp."""
import os
import sys

import yaml
from pxr import Usd, UsdGeom, UsdPhysics

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))
sys.path.insert(0, os.path.join(REPO, 'isaacpjt/repair_shop'))
from tool_setup import spawn_tool_layout


def main():
    cfg_path = os.path.join(REPO, 'isaacpjt/repair_shop/sim_config.yaml')
    with open(cfg_path, encoding='utf-8') as stream:
        cfg = yaml.safe_load(stream)
    stage_path = os.path.join(REPO, 'isaacpjt/repair_shop', cfg['env_usd'])
    stage = Usd.Stage.Open(stage_path)
    assert stage and stage.GetDefaultPrim()
    layout = cfg['tool_layout']
    assert len(layout['items']) == 6
    expected_order = ['socket_wrench_robot1', 'socket_wrench_robot2',
                      'wrench_robot1', 'wrench_robot2', 'drill_robot1', 'drill_robot2']
    assert [item['name'] for item in layout['items']] == expected_order
    expected_yaws = [270.0, 270.0, 90.0, 90.0, 270.0, 270.0]
    actual_yaws = [float(item['pose'][3]) % 360.0 for item in layout['items']]
    assert actual_yaws == expected_yaws
    x_centers = [float(item['pose'][0]) for item in layout['items']]
    assert all(abs(got - want) < 0.002 for got, want in zip(
        [b - a for a, b in zip(x_centers, x_centers[1:])],
        [1.70, 2.40, 1.70, 2.40, 1.70]))
    spawn_tool_layout(stage, layout)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    table_range = cache.ComputeWorldBound(stage.GetPrimAtPath('/World/ToolTable/Top')).ComputeAlignedRange()
    table_min, table_max = table_range.GetMin(), table_range.GetMax()
    table_width = float(table_max[0] - table_min[0])
    assert (x_centers[-1] - x_centers[0]) / table_width > 0.80
    assert abs((x_centers[0] + x_centers[-1]) * 0.5
               - float((table_min[0] + table_max[0]) * 0.5)) < 0.002
    print('item,x,y,z,grasp_x,grasp_y,grasp_z,bottom_z')
    previous_max_x = None
    for item in layout['items']:
        path = f"{layout['root']}/{item['name']}"
        prim = stage.GetPrimAtPath(path)
        target = stage.GetPrimAtPath(path + '/PickTarget')
        assert prim and prim.HasAPI(UsdPhysics.RigidBodyAPI)
        assert target and target.IsValid()
        bound = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        center = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()).ExtractTranslation()
        grasp = UsdGeom.Xformable(target).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()).ExtractTranslation()
        assert float(bound.GetMin()[0]) >= float(table_min[0])
        assert float(bound.GetMax()[0]) <= float(table_max[0])
        assert float(bound.GetMin()[1]) >= float(table_min[1])
        assert float(bound.GetMax()[1]) <= float(table_max[1])
        assert abs(float(bound.GetMin()[2]) - float(table_max[2])) < 0.005, (path, bound)
        if previous_max_x is not None:
            assert float(bound.GetMin()[0]) - previous_max_x > 0.20
        previous_max_x = float(bound.GetMax()[0])
        meshes = [p for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Mesh) or p.IsA(UsdGeom.Cube)
                  or p.IsA(UsdGeom.Cylinder)]
        assert meshes and all(p.HasAPI(UsdPhysics.CollisionAPI) for p in meshes)
        print(f"{item['name']},{center[0]:.3f},{center[1]:.3f},{center[2]:.3f},"
              f"{grasp[0]:.3f},{grasp[1]:.3f},{grasp[2]:.3f},{bound.GetMin()[2]:.3f}")
    for item in layout['hide_prims']:
        assert not stage.GetPrimAtPath(item).IsActive()
    for label in ('driver', 'wrench'):
        config_item = cfg['items'][label]
        assert set(config_item['prim_by_robot']) == {'robot1', 'robot2'}
        assert set(config_item['pick_prim_by_robot']) == {'robot1', 'robot2'}
    socket_config = cfg['items']['socket_wrench']
    assert set(socket_config['prim_by_robot']) == {'robot1', 'robot2'}
    assert set(socket_config['pick_prim_by_robot']) == {'robot1', 'robot2'}
    assert cfg['tool_layout']['items'][0]['pick_offset'] == [-0.05, 0.0, 0.015]
    assert cfg['tool_layout']['items'][-1]['pick_offset'] == [-0.018, 0.0, 0.078]
    print('PASS six tools rest in requested order on the robot-near table edge; '
          'orientations, expanded spacing, and robot-specific grasp targets resolve.')


if __name__ == '__main__':
    main()
