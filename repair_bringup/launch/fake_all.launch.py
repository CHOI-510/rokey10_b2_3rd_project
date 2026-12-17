"""노트북 한 대로 전체 흐름 확인 (Isaac · Nav2 · YOLO 없이)

  ros2 launch repair_bringup fake_all.launch.py [gui:=false] [web:=true] [web_port:=8080] [reset_db:=false] [db_path:=/tmp/repair_fake.db]
                                                [equipment:=true]   # 리프트 · 차량 fake

fake 기록은 /tmp/repair_fake.db 에 따로 쌓이고, 실행할 때마다 새로 시작한다 (reset_db:=false 면 이어서).

로봇 4대분 fake 주행 · 팔 + fake 비전 1개 + 관제 + GUI.
실패 테스트: ros2 param set /robot1/fake_pick_place_server fail_rate 0.5
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FAKE_DB = '/tmp/repair_fake.db'


def _reset_db(context):
    if LaunchConfiguration('reset_db').perform(context).lower() == 'true':
        db_path = LaunchConfiguration('db_path').perform(context)
        for suffix in ('', '-wal', '-shm'):
            try:
                os.remove(db_path + suffix)
            except FileNotFoundError:
                pass
    return []


def generate_launch_description():
    d = os.path.join(get_package_share_directory('repair_bringup'), 'launch')

    def inc(name, condition=None, folder=d, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(folder, name)),
                                        launch_arguments=args.items(), condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('capabilities_profile', default_value='fake', choices=['fake', 'fake_slots']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('web', default_value='false'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('reset_db', default_value='true'),
        DeclareLaunchArgument('db_path', default_value=FAKE_DB),
        DeclareLaunchArgument('cooperative_transport', default_value='false'),
        DeclareLaunchArgument('equipment', default_value='false'),
        DeclareLaunchArgument('apply_demo_inventory', default_value='false'),
        OpaqueFunction(function=_reset_db),
        # 장비는 아래에서 직접 포함 · GroupAction 으로 equipment:=false 가 밖으로 새지 않게
        GroupAction([inc('pc_a.launch.py', use_fake='true', equipment='false')]),
        inc('pc_c.launch.py', use_fake='true'),
        inc('fake_equipment.launch.py', IfCondition(LaunchConfiguration('equipment')),
            os.path.join(get_package_share_directory('repair_equipment'), 'launch')),
        Node(package='repair_control', executable='fake_cooperative_executor', output='screen',
             condition=IfCondition(LaunchConfiguration('cooperative_transport'))),
        inc('pc_b.launch.py', cooperative_transport=LaunchConfiguration('cooperative_transport'), gui=LaunchConfiguration('gui'), web=LaunchConfiguration('web'),
            web_port=LaunchConfiguration('web_port'),
            apply_demo_inventory=LaunchConfiguration('apply_demo_inventory'), capabilities_profile=LaunchConfiguration('capabilities_profile'),
            db_path=LaunchConfiguration('db_path')),                   # fake 기록이 실제 DB 에 섞이지 않게
    ])
