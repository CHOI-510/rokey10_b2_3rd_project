import json
import os
from pathlib import Path

import numpy as np
import omni.replicator.core as rep
from PIL import Image
from isaacsim.core.utils.stage import get_current_stage
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade

from arm_link import world_pose


def capture_hardware(world, app, arms):
    stage = get_current_stage()
    output = Path(os.environ['EXPERIMENT_RUN_DIR']) / 'photos'
    output.mkdir()
    evidence = {}
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        camera_path = '/World/PR112VerificationCamera'
        camera = UsdGeom.Camera.Define(stage, camera_path)
        camera.CreateFocalLengthAttr(28)
        product = rep.create.render_product(camera_path, (720, 520))
        rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        rgb.attach([product])
        for arm in arms:
            robot = arm.rcfg
            name, root, graph = (robot[k] for k in ('name', 'prim', 'graph'))
            chassis = world_pose(f'{root}/chassis_link')[0]
            tray = world_pose(robot['base_tray_prim'])[0]
            group_center = np.mean([world_pose(path)[0] for path in robot["base_tray_slots"].values()], axis=0)
            robot_prims = list(Usd.PrimRange(stage.GetPrimAtPath(root)))
            cameras = [str(p.GetPath()) for p in robot_prims if p.IsA(UsdGeom.Camera)]
            assert any('/FrontD455/' in path for path in cameras), cameras
            assert any('/WristD455/' in path for path in cameras), cameras
            assert stage.GetPrimAtPath(f'{root}/chassis_link/RtxLidar').IsActive()
            laser_tf = stage.GetPrimAtPath(f'{graph}/LaserTF')
            assert laser_tf.GetAttribute('inputs:nodeNamespace').Get() == f'/{name}'
            pedestal = stage.GetPrimAtPath(f'{root}/mid_mount/arm_pedestal')
            colliders = [p for p in Usd.PrimRange(pedestal) if p.HasAPI(UsdPhysics.CollisionAPI)]
            materials = set()
            for p in colliders:
                mat, _ = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial('physics')
                assert mat and mat.GetPrim().HasAPI(UsdPhysics.MaterialAPI), p
                material = UsdPhysics.MaterialAPI(mat.GetPrim())
                materials.add((str(mat.GetPath()), material.GetStaticFrictionAttr().Get(),
                               material.GetDynamicFrictionAttr().Get()))
            suction = stage.GetPrimAtPath(f'{root}/ur_tool0/SurfaceGripper')
            joints = []
            if robot['hardware'] == 'suction':
                assert suction
                joints = [p for p in Usd.PrimRange(stage.GetPrimAtPath(f'{root}/SuctionJoints'))
                          if p.IsA(UsdPhysics.Joint)]
                assert len(joints) == 4
                assert not stage.GetPrimAtPath(f'{root}/joints/gripper_finger_joint').IsActive()
            else:
                assert stage.GetPrimAtPath(f'{root}/joints/gripper_finger_joint').IsActive()
            evidence[name] = {'arm': arm.readiness(), 'tcp': robot['tcp_prim'],
                              'chassis_world_m': list(chassis), 'tray_world_m': list(tray),
                              'tray_colliders': len(colliders), 'materials': sorted(materials),
                              'cameras': cameras, 'surface_gripper_d6_joints': [str(j.GetPath()) for j in joints]}
            front_target = chassis + np.array([0, 0, 0.68])
            for label, eye, target in (
                ('robot', chassis + np.array([1.55, 1.65, 1.55]), front_target),
                ('tray', group_center + np.array([0.01, 0.24, 1.50]), group_center),
            ):
                set_camera_view(eye=eye.tolist(), target=target.tolist(), camera_prim_path=camera_path)
                for _ in range(16):
                    world.step(render=True)
                pixels = np.asarray(rgb.get_data())
                print(f"[pr112] {name}-{label} pixels={pixels.shape} std={float(pixels.std()) if pixels.size else 0}", flush=True)
                assert pixels.ndim == 3 and np.std(pixels[:, :, :3]) > 5, label
                Image.fromarray(pixels[:, :, :3]).save(output / f'{name}-{label}.png')
    path = output.parent / 'hardware-metrics.json'
    path.write_text(json.dumps(evidence, indent=2))
    print(f'[pr112] captured {len(list(output.glob("*.png")))} images and {path}', flush=True)
