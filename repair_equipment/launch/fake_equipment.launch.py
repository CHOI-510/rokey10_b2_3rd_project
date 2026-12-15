"""장비 서버 (equipment.yaml 의 장비마다 1개 · /lift_1 /lift_2 /car_1 /car_2).

  ros2 launch repair_equipment fake_equipment.launch.py                 # 전부 fake
  ros2 launch repair_equipment fake_equipment.launch.py real:=lift_1,lift_2   # 리프트는 Isaac bridge · 나머지 fake
  ros2 launch repair_equipment fake_equipment.launch.py real:=all       # 전부 Isaac bridge
fake_all 에서는 equipment:=true 로 같이 켠다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from repair_common.config_loader import load_equipment


def _nodes(context):
    ids = list(load_equipment().get('equipment') or {})
    real = {s.strip() for s in LaunchConfiguration('real').perform(context).split(',') if s.strip()}
    if 'all' in real:
        real = set(ids)
    unknown = real - set(ids)
    if unknown:
        raise RuntimeError(f'equipment.yaml 에 없는 장비: {sorted(unknown)}')
    return [Node(package='repair_equipment', namespace=eid, output='screen',
                 executable='equipment_bridge_server' if eid in real else 'fake_equipment_server')
            for eid in ids]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='', description='Isaac bridge 로 띄울 장비 (쉼표 · all)'),
        OpaqueFunction(function=_nodes),
    ])
