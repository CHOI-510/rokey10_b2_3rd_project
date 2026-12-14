"""PC B · 이동만 Open-RMF 로 (move_backend:=rmf) · robot1 · robot2. 사용법은 docs/RMF_RUNBOOK.md

  ros2 launch repair_bringup rmf.launch.py                                      # 실주행 · Isaac (TF 위치 · live graph)
  ros2 launch repair_bringup rmf.launch.py profile:=fake db_path:=/tmp/rmf.db    # Fake 주행 (amcl 위치 · 전체 graph)

띄우는 것: nav graph 생성 → RMF traffic schedule · task_state_relay · fleet adapter(repair_rmf) → 관제(pc_b).
주행(Nav2 · move_to_server)은 PC A 의 pc_a.launch.py robots:=robot1,robot2 가 그대로 맡는다.
"""
import json
import os
from pathlib import Path
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from repair_common.config_loader import _config_dir
from repair_common.rmf_graph import generate, load

ROBOTS = ['robot1', 'robot2']


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    profile = arg('profile')
    if profile not in ('live', 'fake'):
        raise ValueError('profile 은 live 또는 fake')
    fake = profile == 'fake'
    common = Path(_config_dir())
    navigation = Path(get_package_share_directory('repair_navigation'))
    graph_dir = Path(arg('graph_dir')).expanduser()
    db_path = os.path.abspath(os.path.expanduser(arg('db_path')))
    manifest = generate(common, navigation / 'maps/shop.yaml', navigation / 'params/nav2_params.yaml',
                        graph_dir, robot_ids=ROBOTS)
    allowed = manifest['public_destinations' if fake else 'live_allowlist']
    policy = load(common / 'rmf_policy.yaml')
    sim = not fake
    pose_source = 'amcl' if fake else 'tf'
    pc_b = Path(get_package_share_directory('repair_bringup')) / 'launch/pc_b.launch.py'
    print(f'[rmf.launch] 허용 목적지 {len(allowed)}곳 · graph {graph_dir} · DB {db_path}\n'
          f'[rmf.launch] graph 상세: {json.dumps(manifest["fixed_heading_only"])} 는 실주행 제외')
    return [
        Node(package='rmf_traffic_ros2', executable='rmf_traffic_schedule',
             parameters=[{'use_sim_time': sim}], output='screen'),
        Node(package='repair_rmf', executable='task_state_relay', output='screen',
             parameters=[{'port': urlparse(policy['server_uri']).port}]),
        Node(package='repair_rmf', executable='adapter', output='screen', parameters=[{
            'graph_file': str(graph_dir / f'{"fake" if fake else "live"}.graph.yaml'),
            'fleet_file': str(graph_dir / 'fleet.yaml'), 'server_uri': policy['server_uri'],
            'robots': ','.join(ROBOTS), 'allow_concurrent_motion': True, 'ownership_db': db_path,
            'pose_source': pose_source, 'use_sim_time': sim, 'goal_timeout_sec': 180.0}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pc_b)),
            launch_arguments={'move_backend': 'rmf', 'robots': ','.join(ROBOTS), 'db_path': db_path,
                              'rmf_pose_source': pose_source, 'rmf_allowed_waypoints': ','.join(allowed),
                              'gui': arg('gui'), 'web': arg('web')}.items(),
            condition=IfCondition(LaunchConfiguration('control'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='live', description='live(Isaac · 실주행) · fake'),
        DeclareLaunchArgument('discovery_range', default_value='',
                              description='ROS_AUTOMATIC_DISCOVERY_RANGE · 비우면 터미널 환경 그대로'),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/repair.db')),
        DeclareLaunchArgument('graph_dir', default_value=os.path.expanduser('~/.ros/rmf_graph')),
        DeclareLaunchArgument('control', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('web', default_value='false'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', LaunchConfiguration('discovery_range'),
                               condition=IfCondition(PythonExpression(
                                   ["'", LaunchConfiguration('discovery_range'), "' != ''"]))),
        OpaqueFunction(function=setup),
    ])
