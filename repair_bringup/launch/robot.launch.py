"""로봇 1대분 (주행 + 팔 세트). namespace 하나로 묶는다.

  ros2 launch repair_bringup robot.launch.py ns:=robot1 use_fake:=true
  부분 fake (통합 날 단계별 확인): fake_nav:=true 또는 fake_manip:=true
"""
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

from repair_common.config_loader import load_locations, load_robots, location_xyyaw


def _params_for(ns: str, src: Path) -> str:
    """nav2_params.yaml 의 AMCL 초기 위치를 그 로봇의 충전소(robots.yaml home)로 바꾼 사본.
    파일 하나를 4대가 같이 쓰면 robot2~4 도 robot1 자리(charge_A)에서 시작한다고 믿어 측위가 깨진다."""
    params = yaml.safe_load(src.read_text(encoding='utf-8'))
    home = load_robots()['robots'].get(ns, {}).get('home')
    if home:
        x, y, yaw = location_xyyaw(load_locations(), home)
        amcl = params.setdefault('amcl', {}).setdefault('ros__parameters', {})
        amcl['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    out = Path(tempfile.gettempdir()) / f'repair_nav2_{ns}.yaml'
    out.write_text(yaml.safe_dump(params, allow_unicode=True, sort_keys=False), encoding='utf-8')
    return str(out)


def _setup(context):
    ns = LaunchConfiguration('ns').perform(context)
    fake = LaunchConfiguration('use_fake').perform(context).lower() == 'true'

    def flag(name):   # 비워두면 use_fake 를 따른다
        v = LaunchConfiguration(name).perform(context).lower()
        return fake if v == '' else v == 'true'

    actions = []
    nodes = []
    if flag('fake_nav'):
        nodes.append(Node(package='repair_navigation', executable='fake_move_to_server', output='screen'))
    else:
        nav2 = Path(get_package_share_directory('nav2_bringup'))
        navigation = Path(get_package_share_directory('repair_navigation'))
        # Nav2 owns its namespace and remaps /tf and /tf_static to relative names.
        actions.append(GroupAction([
            # Docking velocity uses the existing Nav2 smoothing and collision monitor path.
            SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
                launch_arguments={
                    'namespace': ns,
                    'use_namespace': 'True',
                    'map': str(navigation / 'maps/shop.yaml'),
                    'params_file': _params_for(ns, navigation / 'params/nav2_params.yaml'),
                    'use_sim_time': 'true',
                    'autostart': 'true',
                    'use_composition': 'True',
                }.items(),
            ),
        ]))
        tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        nodes.extend([
            Node(
                package='robot_localization', executable='ekf_node', name='ekf',
                parameters=[str(navigation / 'params/ekf.yaml')],
                remappings=tf_remappings, output='screen',
            ),
            Node(
                package='repair_navigation', executable='move_to_server', output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'scan_refine': ParameterValue(LaunchConfiguration('scan_refine'), value_type=bool),
                    'encounter_yield': ParameterValue(LaunchConfiguration('encounter_yield'), value_type=bool),
                }],
                remappings=tf_remappings,
            ),
        ])
    if flag('fake_manip'):
        nodes.append(Node(package='repair_manipulator', executable='fake_pick_place_server', output='screen'))
    else:
        nodes.append(Node(package='repair_manipulator', executable='pick_place_server', output='screen'))
    return actions + [GroupAction([PushRosNamespace(ns)] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='robot1'),
        DeclareLaunchArgument('use_fake', default_value='false'),
        DeclareLaunchArgument('fake_nav', default_value=''),
        DeclareLaunchArgument('fake_manip', default_value=''),
        DeclareLaunchArgument('scan_refine', default_value='false'),
        DeclareLaunchArgument('encounter_yield', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
