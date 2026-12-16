"""로봇 1대분 (주행 + 팔 세트). namespace 하나로 묶는다.

  ros2 launch repair_bringup robot.launch.py ns:=robot1 use_fake:=true
  부분 fake (통합 날 단계별 확인): fake_nav:=true 또는 fake_manip:=true
"""
import math
import os
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

from repair_common.nav_profile import apply_profile
from repair_common.config_loader import ConfigLoader, load_locations, load_robots, location_xyyaw


def _params_for(ns: str, src: Path, drive_gate=False, collision_map=False, nav_profile=None) -> str:
    """nav2_params.yaml 의 AMCL 초기 위치를 그 로봇의 충전소(robots.yaml home)로 바꾼 사본.
    파일 하나를 4대가 같이 쓰면 robot2~4 도 robot1 자리(charge_A)에서 시작한다고 믿어 측위가 깨진다."""
    params = yaml.safe_load(src.read_text(encoding='utf-8'))
    if nav_profile is not None:
        apply_profile(params, ConfigLoader().load('safety/navigation.yaml'), nav_profile)
    if drive_gate:
        monitor = params['collision_monitor']['ros__parameters']
        monitor['cmd_vel_out_topic'] = 'cmd_vel_monitored'
    if collision_map:
        costmap = params['global_costmap']['global_costmap']['ros__parameters']
        costmap['static_layer']['map_topic'] = f'/{ns}/collision_map'
    home = load_robots()['robots'].get(ns, {}).get('home')
    if home:
        x, y, yaw = location_xyyaw(load_locations(), home)
        amcl = params.setdefault('amcl', {}).setdefault('ros__parameters', {})
        amcl['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', prefix=f'repair_nav2_{ns}_',
                                     suffix='.yaml', delete=False) as output:
        yaml.safe_dump(params, output, allow_unicode=True, sort_keys=False)
    return output.name


def _setup(context):
    ns = LaunchConfiguration('ns').perform(context)
    if ns not in load_robots()['robots']:
        raise RuntimeError(f'robots.yaml 에 없는 로봇: {ns}')
    sim_time = LaunchConfiguration('use_sim_time')
    sim_time_parameter = ParameterValue(sim_time, value_type=bool)
    fake = LaunchConfiguration('use_fake').perform(context).lower() == 'true'

    def flag(name):   # 비워두면 use_fake 를 따른다
        v = LaunchConfiguration(name).perform(context).lower()
        return fake if v == '' else v == 'true'

    sensor_mode = LaunchConfiguration('sensor_odom').perform(context).lower()
    if sensor_mode not in ('true', 'false'):
        raise RuntimeError('sensor_odom must be true or false')
    sensor_odom = sensor_mode == 'true'
    lidar_icp = LaunchConfiguration('lidar_icp').perform(context) == 'true'
    if lidar_icp and not sensor_odom:
        raise RuntimeError('lidar_icp requires sensor_odom')
    if sensor_odom and flag('fake_nav'):
        raise RuntimeError('sensor_odom requires real navigation')
    actions = []
    nodes = []
    run_nav = LaunchConfiguration('nav').perform(context).lower() != 'false'      # up.launch.py 가 PC 별로 나눠 켤 때
    run_manip = LaunchConfiguration('manip').perform(context).lower() != 'false'
    if not run_nav:
        pass
    elif flag('fake_nav'):
        nodes.append(Node(package='repair_navigation', executable='fake_move_to_server', output='screen'))
    else:
        nav2 = Path(get_package_share_directory('nav2_bringup'))
        navigation = Path(get_package_share_directory('repair_navigation'))
        require_mode = LaunchConfiguration('require_sim_mode').perform(context).lower() == 'true'
        wheel_names = ['']
        ekf_config = navigation / 'params/ekf_sensor.yaml' if sensor_odom else navigation / 'params/ekf.yaml'
        if sensor_odom:
            actions.append(LogInfo(msg=f'[{ns}] sensor_odom requires matching Isaac --sensor-odom '
                                       'and fresh IMU, wheels, EKF and TF.'))
            wheel_config_path = Path(LaunchConfiguration('wheel_kinematics_file').perform(context))
            wheel_document = yaml.safe_load(wheel_config_path.read_text(encoding='utf-8')) or {}
            wheel_params = (wheel_document.get('/**') or {}).get('ros__parameters') or {}
            wheel_names = wheel_params.get('wheel_names') or []
            matrix = wheel_params.get('wheel_rate_matrix') or []
            if (len(wheel_names) != 4 or len(set(wheel_names)) != 4
                    or any(not isinstance(name, str) or not name for name in wheel_names)
                    or len(matrix) != 12
                    or any(type(value) not in (int, float) or not math.isfinite(value)
                           for value in matrix)):
                raise RuntimeError(
                    f'sensor_odom requires four verified wheel_names and a row-major 12-value '
                    f'wheel_rate_matrix in {wheel_config_path}')
            if sim_time.perform(context).lower() != 'true':
                raise RuntimeError('Isaac sensor_odom requires use_sim_time:=true')
            if flag('encounter_yield'):
                raise RuntimeError('Sensor drive does not support encounter_yield')
            nodes.append(Node(
                package='repair_navigation', executable='wheel_odometry', output='screen',
                parameters=[str(wheel_config_path), {'use_sim_time': sim_time_parameter}],
            ))
            if lidar_icp:
                ekf_config = navigation / 'params/ekf_lidar_icp.yaml'

                nodes.append(Node(
                    package="rtabmap_odom",
                    executable="icp_odometry",
                    name="lidar_odometry",
                    output="screen",
                    parameters=[{
                        "use_sim_time": True,
                        "frame_id": "base_link",
                        "odom_frame_id": "lidar_odom",
                        "publish_tf": False,
                        "publish_null_when_lost": False,
                        "ground_truth_frame_id": "",
                        "guess_frame_id": "",
                        "qos": 2,
                        "scan_range_min": 0.35,
                        "Reg/Strategy": "1",
                        "Reg/Force3DoF": "true",
                        "Icp/CorrespondenceRatio": "0.35",
                        "Icp/MaxCorrespondenceDistance": "0.20",
                        "Odom/ResetCountdown": "3",
                    }],
                    remappings=[
                        ("scan", "scan"),
                        ("odom", "lidar/odom"),
                        ("/tf", "tf"),
                        ("/tf_static", "tf_static"),
                    ],
                ))

        # Nav2 owns its namespace and remaps /tf and /tf_static to relative names.
        nav2_params = LaunchConfiguration('nav2_params_file').perform(context)
        params_file = _params_for(
            ns, Path(nav2_params) if nav2_params else navigation / 'params/nav2_params.yaml',
            drive_gate=True, collision_map=True,
            nav_profile=LaunchConfiguration('nav_profile').perform(context) if not nav2_params else None)
        collision_map = navigation / 'maps/shop_collision.yaml'
        nodes.extend([
            Node(
                package='nav2_map_server', executable='map_server', name='collision_map_server',
                parameters=[{'use_sim_time': sim_time_parameter, 'yaml_filename': str(collision_map),
                             'topic_name': 'collision_map', 'frame_id': 'map'}], output='screen',
            ),
            Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_collision_map',
                parameters=[{'use_sim_time': sim_time_parameter, 'autostart': True,
                             'node_names': ['collision_map_server']}], output='screen',
            ),
        ])

        def remove_params(_context):
            Path(params_file).unlink(missing_ok=True)

        actions.append(RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=remove_params)])))
        actions.append(GroupAction([
            # Docking velocity uses the existing Nav2 smoothing and collision monitor path.
            SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
                launch_arguments={
                    'namespace': ns,
                    'use_namespace': 'True',
                    'map': str(navigation / 'maps/shop.yaml'),
                    'params_file': params_file,
                    'use_sim_time': sim_time,
                    'autostart': 'true',
                    'use_composition': 'True',
                }.items(),
            ),
        ]))
        tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        move_to_params = LaunchConfiguration('move_to_params_file').perform(context)
        move_to_overrides = [move_to_params] if move_to_params else []
        nodes.extend([
            Node(
                package='robot_localization', executable='ekf_node', name='ekf',
                parameters=[str(ekf_config), {'use_sim_time': sim_time_parameter}],
                remappings=tf_remappings, output='screen',
            ),
            Node(
                package='repair_navigation', executable='move_to_server', output='screen',
                parameters=[*move_to_overrides, {
                    'use_sim_time': sim_time_parameter,
                    'drive_gate': True,
                    'sensor_odom': sensor_odom,
                    'require_sim_mode': require_mode,
                    'sensor_wheel_names': wheel_names,
                    'sensor_freshness_sec': ParameterValue(
                        LaunchConfiguration('sensor_freshness_sec'), value_type=float),
                    'scan_refine': ParameterValue(LaunchConfiguration('scan_refine'), value_type=bool),
                    'encounter_yield': ParameterValue(LaunchConfiguration('encounter_yield'), value_type=bool),
                }],
                remappings=tf_remappings,
            ),
        ])
    if not run_manip:
        pass
    elif flag('fake_manip'):
        nodes.append(Node(package='repair_manipulator', executable='fake_pick_place_server', output='screen'))
        nodes.append(Node(package='repair_manipulator', executable='fake_manip_task_server', output='screen'))
    else:
        if LaunchConfiguration('manip_task').perform(context).lower() == 'true':
            nodes.append(Node(package='repair_manipulator', executable='manip_task_server', output='screen'))
        seed = LaunchConfiguration('toolbox_seed').perform(context).lower() == 'true'
        params = {'use_sim_time': sim_time_parameter}
        if seed:
            front = ConfigLoader().load('manipulation/observation_profiles.yaml')['profiles']['toolbox_front']
            params['toolbox_seed_max_age_s'] = front['seed_max_age_sim_s']
        nodes.append(Node(package='repair_manipulator', executable='pick_place_server', output='screen',
                          parameters=[params]))
    return actions + [GroupAction([PushRosNamespace(ns)] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('ns', default_value='robot1'),
        DeclareLaunchArgument('nav', default_value='true', description='주행(Nav2 · EKF · move_to) 실행 · false 면 다른 PC 가 맡음'),
        DeclareLaunchArgument('toolbox_seed', default_value='false'),
        DeclareLaunchArgument('manip', default_value='true', description='팔 작업 서버 실행 · false 면 다른 PC 가 맡음'),
        DeclareLaunchArgument('use_fake', default_value='false'),
        DeclareLaunchArgument('fake_nav', default_value=''),
        DeclareLaunchArgument('fake_manip', default_value=''),
        DeclareLaunchArgument('manip_task', default_value='false', description='ManipTask 번역 서버 실행 (capabilities.yaml manip_task 와 함께 켠다)'),
        DeclareLaunchArgument('lidar_icp', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('scan_refine', default_value='false'),
        DeclareLaunchArgument('nav_profile', default_value='baseline', choices=['baseline', 'anticipatory']),
        DeclareLaunchArgument('nav2_params_file', default_value=''),
        DeclareLaunchArgument('move_to_params_file', default_value=''),
        DeclareLaunchArgument('encounter_yield', default_value='false'),
        DeclareLaunchArgument('require_sim_mode', default_value='true'),
        DeclareLaunchArgument('sensor_freshness_sec', default_value='0.35'),
        DeclareLaunchArgument('sensor_odom', default_value='false'),
        DeclareLaunchArgument(
            'wheel_kinematics_file',
            default_value=os.path.join(get_package_share_directory('repair_navigation'),
                                       'params/wheel_kinematics.yaml')),
        OpaqueFunction(function=_setup),
    ])
