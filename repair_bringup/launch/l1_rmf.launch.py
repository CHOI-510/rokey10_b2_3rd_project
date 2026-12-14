"""L1 infrastructure only. The supervised runner commissions the control node."""
from pathlib import Path
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from repair_common.rmf_graph import load


def infrastructure(context):
    config = Path(LaunchConfiguration('common').perform(context))
    policy = load(config / 'rmf_policy.yaml')
    if policy['traffic'] != 'single':
        raise RuntimeError('Pinned L1 runs the single-robot policy only')
    base = Path(LaunchConfiguration('graph_dir').perform(context))
    profile = LaunchConfiguration('profile').perform(context)
    if profile not in ('fake', 'live'):
        raise ValueError('L1 profile must be fake or live')
    fake = profile == 'fake'
    nav = Path(get_package_share_directory('repair_bringup')) / 'launch' / 'pc_a.launch.py'
    sim = not fake
    external_nav = LaunchConfiguration('external_nav').perform(context) == 'true'
    if fake and external_nav:
        raise ValueError('external_nav requires live profile')
    navigation = [] if external_nav else [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav)), launch_arguments={
            'robots': policy['robot_id'], 'use_fake': str(fake).lower(),
            'use_sim_time': str(sim).lower(),
        }.items()),
    ]
    return navigation + [
        Node(package='rmf_traffic_ros2', executable='rmf_traffic_schedule',
             parameters=[{'use_sim_time': sim}], output='screen'),
        Node(package='repair_rmf', executable='task_state_relay', output='screen',
             parameters=[{'port': urlparse(policy['server_uri']).port}]),
        Node(package='repair_rmf', executable='adapter', parameters=[{
            'graph_file': str(base / f'{profile}.graph.yaml'), 'fleet_file': str(base / 'fleet.yaml'),
            'server_uri': policy['server_uri'], 'use_sim_time': sim,
            'pose_source': 'amcl' if fake else 'tf', 'goal_timeout_sec': 180.0,
        }], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('common'), DeclareLaunchArgument('graph_dir'),
        DeclareLaunchArgument('profile', default_value='fake'),
        DeclareLaunchArgument('external_nav', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=infrastructure),
    ])
