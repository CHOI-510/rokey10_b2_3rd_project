import json
import shutil
from pathlib import Path
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade
from clone_spawn import build_spawn_scene
from spawn import load_config
from unified_env import setup_unified_scene, verify_unified_stage

config = load_config('pocket')
config['robots'] = config['robots'][:3]
for robot in config['robots']:
    name = robot['name']
    robot.update(prim=f'/World/{name}', graph=f'/World/{name.capitalize()}ROS2',
                 tcp_prim=f'/World/{name}/gripper_center')
front, = Path('isaacpjt/assets/environment/repair_shop').glob('*_front_arm.usd')
copy = front.with_name('pr112_geometry_derived.usd')
shutil.copy2(front, copy)
config['physics_lidar'] = True
path = build_spawn_scene(str(copy.resolve()), config)
stage = Usd.Stage.Open(path)
setup_unified_scene(stage, config)
assert verify_unified_stage(stage, config)['ok']
result = {}
for robot in config['robots']:
    name, root, graph = (robot[k] for k in ('name', 'prim', 'graph'))
    graph_prim = stage.GetPrimAtPath(graph)
    for node in ('OdomTopic', 'LaserTF', 'Command'):
        assert stage.GetPrimAtPath(f'{graph}/{node}').GetAttribute('inputs:nodeNamespace').Get() == f'/{name}'
    for node, rel, target in [('Odometry', 'chassisPrim', 'chassis_link'),
                              ('Actuation', 'targetPrim', 'chassis_link')]:
        expected = f'{root}/{target}'
        assert expected in map(str, stage.GetPrimAtPath(f'{graph}/{node}').GetRelationship(f'inputs:{rel}').GetTargets())
        assert stage.GetPrimAtPath(expected).IsActive()
    assert stage.GetPrimAtPath(f'{root}/chassis_link/RtxLidar').IsActive()
    assert not stage.GetPrimAtPath(f'{graph}/Scan')
    assert not stage.GetPrimAtPath(f'{graph}/LidarRender')
    robot_prims = list(Usd.PrimRange(stage.GetPrimAtPath(root)))
    cameras = [str(prim.GetPath()) for prim in robot_prims if prim.IsA(UsdGeom.Camera) and 'D455' in str(prim.GetPath())]
    assert any('WristD455' in path for path in cameras)
    finger_joint = stage.GetPrimAtPath(f'{root}/joints/gripper_finger_joint')
    assert finger_joint.IsActive() == (robot['hardware'] == 'gripper')
    pedestal = stage.GetPrimAtPath(f'{root}/mid_mount/arm_pedestal')
    colliders = [prim for prim in Usd.PrimRange(pedestal) if prim.HasAPI(UsdPhysics.CollisionAPI)]
    assert colliders
    transforms = UsdGeom.XformCache()
    chassis = stage.GetPrimAtPath(f'{root}/chassis_link')
    chassis_inverse = transforms.GetLocalToWorldTransform(chassis).GetInverse()
    arm_base = stage.GetPrimAtPath(f'{root}/ur_base_link')
    tcp = stage.GetPrimAtPath(robot['tcp_prim'])
    arm_in_chassis = transforms.GetLocalToWorldTransform(arm_base) * chassis_inverse
    tcp_in_chassis = transforms.GetLocalToWorldTransform(tcp) * chassis_inverse
    result[name] = {
        'graph': str(graph_prim.GetPath()),
        'hardware': robot['hardware'],
        'tcp': robot['tcp_prim'],
        'arm_mount_chassis_xyz_m': list(arm_in_chassis.ExtractTranslation()),
        'tcp_chassis_xyz_m': list(tcp_in_chassis.ExtractTranslation()),
        'finger_joint_active': finger_joint.IsActive(),
        'cameras': cameras,
        'articulation_roots': [str(p.GetPath()) for p in robot_prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)],
        'tray_slots': robot['base_tray_slots'],
        'tray_colliders': len(colliders),
        'physical_bindings': sum(bool(UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial('physics')[0]) for p in colliders),
    }
print(json.dumps(result, indent=2, ensure_ascii=False))
