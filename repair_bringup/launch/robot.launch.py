"""로봇 1대분 (주행 + 팔 세트). namespace 하나로 묶는다.

  ros2 launch repair_bringup robot.launch.py ns:=robot1 use_fake:=true
  부분 fake (통합 날 단계별 확인): fake_nav:=true 또는 fake_manip:=true
"""
import math
import os
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from repair_common import names
from repair_common.nav_profile import apply_footprint, apply_profile
from repair_common.config_loader import ConfigLoader, load_locations, load_robots, location_xyyaw


def _params_for(ns: str, src: Path, drive_gate=False, collision_map=False, nav_profile=None, isolated_escape=False) -> str:
    """nav2_params.yaml 의 AMCL 초기 위치를 그 로봇의 충전소(robots.yaml home)로 바꾼 사본.
    파일 하나를 4대가 같이 쓰면 robot2~4 도 robot1 자리(charge_A)에서 시작한다고 믿어 측위가 깨진다."""
    params = yaml.safe_load(src.read_text(encoding='utf-8'))
    navigator = params.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})
    navigators = navigator.setdefault('navigators', ['navigate_to_pose'])
    if 'navigate_through_poses' not in navigators:
        navigators.append('navigate_through_poses')
    navigator.setdefault('navigate_through_poses', {
        'plugin': 'nav2_bt_navigator::NavigateThroughPosesNavigator'})
    bt_xml = src.parent.parent / 'behavior_trees/charge_return.xml'
    if not bt_xml.is_file():
        bt_xml = Path(get_package_share_directory('repair_navigation')) / 'behavior_trees/charge_return.xml'
    if bt_xml.is_file():
        navigator.setdefault('default_nav_through_poses_bt_xml', str(bt_xml))
    safety = ConfigLoader().load('safety/navigation.yaml')
    if nav_profile is None:
        apply_footprint(params, safety)
    else:
        apply_profile(params, safety, nav_profile)
    if ns == 'robot3':
        robot3_safety_path = src.parent / 'multi_robot/robot3_safety.yaml'
        if not robot3_safety_path.is_file():
            robot3_safety_path = Path(get_package_share_directory('repair_navigation')) / 'params/multi_robot/robot3_safety.yaml'
        robot3_safety = yaml.safe_load(robot3_safety_path.read_text(encoding='utf-8'))
        apply_footprint(params, robot3_safety)
        params['collision_monitor']['ros__parameters']['Stop']['points'] = str(robot3_safety['stop_polygon_m'])
    if drive_gate:
        monitor = params['collision_monitor']['ros__parameters']
        monitor['cmd_vel_out_topic'] = 'cmd_vel_monitored'
        if isolated_escape or nav_profile is None or load_robots()['robots'][ns].get('hardware') == 'suction':
            stop = monitor.get('Stop', {})
            scan = monitor.get('scan', {})
            timeout = monitor.get('source_timeout', 0)
            scan_timeout = scan.get('source_timeout', timeout)
            if ('Stop' not in monitor.get('polygons', []) or stop.get('action_type') != 'stop'
                    or not stop.get('enabled') or 'scan' not in monitor.get('observation_sources', [])
                    or not scan.get('enabled') or scan.get('type') != 'scan'
                    or scan.get('topic') != 'scan' or monitor.get('cmd_vel_in_topic') != 'cmd_vel_smoothed'
                    or monitor.get('enable_stamped_cmd_vel', False)
                    or not all(math.isfinite(value) and value > 0 for value in (timeout, scan_timeout))):
                raise RuntimeError('Custom Nav2 parameters and local escape require the normal LiDAR Stop, '
                                   'source timeout and cmd_vel_smoothed input')
        if isolated_escape:
            monitor['state_topic'] = 'collision_monitor_state'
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

    def setting(name, default=False):
        value = LaunchConfiguration(name).perform(context)
        return default if value == '' else value.lower() == 'true'

    actions = []
    nodes = []
    run_nav = LaunchConfiguration('nav').perform(context).lower() != 'false'
    run_manip = LaunchConfiguration('manip').perform(context).lower() != 'false'
    real_nav = run_nav and not flag('fake_nav')
    sensor_odom = setting('sensor_odom', real_nav)
    lidar_icp_arg = LaunchConfiguration('lidar_icp').perform(context).lower()
    if lidar_icp_arg:
        lidar_icp = lidar_icp_arg == 'true'
    elif sensor_odom:
        try:
            get_package_share_directory('rtabmap_odom')
            lidar_icp = True
        except PackageNotFoundError:
            lidar_icp = False
    else:
        lidar_icp = False
    if run_nav and lidar_icp and not sensor_odom:
        raise RuntimeError('lidar_icp requires sensor_odom')
    if run_nav and sensor_odom and not real_nav:
        raise RuntimeError('sensor_odom requires real navigation')
    escape = setting('isolated_local_escape')
    forward_vision = setting('forward_vision', real_nav)
    slowdown = setting('vision_slowdown', forward_vision)
    if run_nav and escape and (not sensor_odom or ns not in ('robot1', 'robot2', 'robot3')):
        raise RuntimeError('isolated_local_escape requires sensor drive on robot1, robot2 or robot3')
    if run_nav and slowdown and not forward_vision:
        raise RuntimeError('vision_slowdown requires forward_vision')
    if run_nav and flag('fake_nav') and forward_vision:
        raise RuntimeError('forward_vision requires real navigation')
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
            wheel_config = LaunchConfiguration('wheel_kinematics_file').perform(context)
            if not wheel_config and ns not in ('robot1', 'robot2', 'robot3'):
                raise RuntimeError(f'{ns}: explicit wheel calibration required')
            wheel_config_path = (Path(wheel_config).expanduser() if wheel_config else
                                 navigation / 'params/robot1_wheel_kinematics_lidar_icp.yaml')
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

        tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        move_to_features = {'isolated_local_escape': escape, 'vision_slowdown': slowdown}
        if escape:
            from repair_navigation.local_escape import require_protected_body

            bounds = yaml.safe_load(LaunchConfiguration('isolated_escape_body_bounds').perform(context))
            if not isinstance(bounds, list) or any(type(value) not in (int, float) for value in bounds):
                raise RuntimeError('isolated_escape_body_bounds requires a measured [xmin,ymin,xmax,ymax] list')
            bounds = [float(value) for value in bounds]
            require_protected_body(bounds)
            move_to_features['isolated_escape_body_bounds'] = bounds
            escape_overrides = {}
            if ns == 'robot3':
                robot3_safety = yaml.safe_load((navigation / 'params/multi_robot/robot3_safety.yaml').read_text(encoding='utf-8'))
                move_to_features['escape_forward_extension_m'] = robot3_safety['escape_forward_extension_m']
                escape_overrides = {f'EscapeStop.{key}.points': str(value)
                                    for key, value in robot3_safety['escape_polygons'].items()}
            nodes.extend([
                Node(package='nav2_collision_monitor', executable='collision_monitor',
                     name='escape_collision_monitor', remappings=tf_remappings, output='screen',
                     parameters=[str(navigation / 'params/escape_collision_monitor.yaml'),
                                 *([escape_overrides] if escape_overrides else []),
                                 {'use_sim_time': sim_time_parameter}]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_escape', output='screen',
                     parameters=[{'use_sim_time': sim_time_parameter, 'autostart': True,
                                  'node_names': ['escape_collision_monitor']}]),
            ])
        if forward_vision:
            stream = ConfigLoader().load('vision/streams.yaml')['navigation']
            model_path = LaunchConfiguration('nav_vision_weights').perform(context) or os.getenv(stream['model_env'])
            detector_params = {
                'use_sim_time': sim_time_parameter, 'robot_namespace': ns,
                'rgb_topic': names.ns(ns, names.NAV_CAM_RGB),
                'camera_reliable': False, 'confidence': 0.35, 'cpu_threads': 2,
            }
            validated_weights = Path.home() / 'robot_models/navigation/yolo11n.pt'
            if not model_path and validated_weights.is_file():
                model_path = str(validated_weights)
            if model_path:
                detector_params['model_path'] = model_path
            nodes.append(Node(package='repair_navigation_vision', executable='nav_camera_detector',
                              prefix=[EnvironmentVariable('REPAIR_VISION_PYTHON', default_value='')],
                              output='screen', parameters=[detector_params]))

        # Nav2 owns its namespace and remaps /tf and /tf_static to relative names.
        nav2_params = LaunchConfiguration('nav2_params_file').perform(context)
        profile = LaunchConfiguration('nav_profile').perform(context)
        source = Path(nav2_params) if nav2_params else navigation / 'params' / (
            'nav2_validated_forward.yaml' if profile == 'baseline' else 'nav2_params.yaml')
        params_file = _params_for(
            ns, source,
            drive_gate=True, collision_map=True, isolated_escape=escape,
            nav_profile=profile if not nav2_params and profile != 'baseline' else None)
        collision_map = navigation / 'maps/shop_collision.yaml'
        composable_nodes = [
            ComposableNode(
                package='nav2_map_server', plugin='nav2_map_server::MapServer',
                name='collision_map_server', namespace=ns,
                parameters=[{'use_sim_time': sim_time_parameter, 'yaml_filename': str(collision_map),
                             'topic_name': 'collision_map', 'frame_id': 'map'}],
            ),
        ]
        managed_nodes = ['collision_map_server']
        if load_robots()['robots'][ns].get('hardware') == 'suction':
            with open(params_file, encoding='utf-8') as stream:
                stock_monitor = yaml.safe_load(stream)['collision_monitor']['ros__parameters']
            stock_monitor.update(cmd_vel_in_topic='cmd_vel_stock',
                                 cmd_vel_out_topic='cmd_vel_stock_monitored',
                                 state_topic='stock_collision_monitor_state')
            move_to_features['stock_retreat'] = True
            composable_nodes.append(ComposableNode(
                package='nav2_collision_monitor',
                plugin='nav2_collision_monitor::CollisionMonitor',
                name='stock_collision_monitor', namespace=ns, remappings=tf_remappings,
                parameters=[stock_monitor, {'use_sim_time': sim_time_parameter}],
            ))
            managed_nodes.append('stock_collision_monitor')
        composable_nodes.append(ComposableNode(
            package='nav2_lifecycle_manager',
            plugin='nav2_lifecycle_manager::LifecycleManager',
            name='lifecycle_manager_collision_map', namespace=ns,
            parameters=[{'use_sim_time': sim_time_parameter, 'autostart': True,
                         'node_names': managed_nodes}],
        ))
        actions.append(ComposableNodeContainer(
            package='rclcpp_components', executable='component_container_isolated',
            name='collision_map_container', namespace=ns,
            composable_node_descriptions=composable_nodes, output='screen',
        ))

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
                    'use_composition': LaunchConfiguration('nav_composition').perform(context),
                }.items(),
            ),
        ]))
        move_to_params = LaunchConfiguration('move_to_params_file').perform(context)
        scan_refine = setting('scan_refine', sensor_odom)
        move_to_overrides = [{'scan_boundary_inset_m': 0.05}] if sensor_odom and scan_refine else []
        if move_to_params:
            move_to_overrides.append(move_to_params)
        terminal_recovery = LaunchConfiguration('terminal_recovery').perform(context)
        if terminal_recovery or not move_to_params or not sensor_odom:
            move_to_features['terminal_recovery'] = setting('terminal_recovery', sensor_odom and scan_refine)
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
                    **move_to_features,
                    'drive_gate': True,
                    'sensor_odom': sensor_odom,
                    'require_sim_mode': require_mode,
                    'sensor_wheel_names': wheel_names,
                    'sensor_freshness_sec': ParameterValue(
                        LaunchConfiguration('sensor_freshness_sec'), value_type=float),
                    'scan_refine': scan_refine,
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
        params = {'use_sim_time': sim_time_parameter,
                  'toolbox_slot_execution': ParameterValue(LaunchConfiguration('toolbox_slot_execution'),
                                                           value_type=bool)}
        profiles = ConfigLoader().load('manipulation/observation_profiles.yaml')['profiles']
        params['retail_observation_max_age_s'] = profiles['retail_shelf']['observation_max_age_sim_s']
        if seed:
            front = profiles['toolbox_front']
            params['toolbox_seed_max_age_s'] = front['seed_max_age_sim_s']
        nodes.append(Node(package='repair_manipulator', executable='pick_place_server', output='screen',
                          parameters=[params]))
    return actions + [GroupAction([PushRosNamespace(ns)] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('ns', default_value='robot1'),
        DeclareLaunchArgument('nav', default_value='true', description='주행(Nav2 · EKF · move_to) 실행 · false 면 다른 PC 가 맡음'),
        DeclareLaunchArgument('toolbox_slot_execution', default_value='false'),
        DeclareLaunchArgument('toolbox_seed', default_value='false'),
        DeclareLaunchArgument('manip', default_value='true', description='팔 작업 서버 실행 · false 면 다른 PC 가 맡음'),
        DeclareLaunchArgument('use_fake', default_value='false'),
        DeclareLaunchArgument('fake_nav', default_value=''),
        DeclareLaunchArgument('fake_manip', default_value=''),
        DeclareLaunchArgument('manip_task', default_value='false', description='ManipTask 번역 서버 실행 (capabilities.yaml manip_task 와 함께 켠다)'),
        DeclareLaunchArgument('lidar_icp', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('scan_refine', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('terminal_recovery', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('nav_profile', default_value='baseline', choices=['baseline', 'anticipatory']),
        DeclareLaunchArgument('nav2_params_file', default_value=''),
        DeclareLaunchArgument('move_to_params_file', default_value=''),
        DeclareLaunchArgument('encounter_yield', default_value='false'),
        DeclareLaunchArgument('require_sim_mode', default_value='true'),
        DeclareLaunchArgument('sensor_freshness_sec', default_value='0.35'),
        DeclareLaunchArgument('sensor_odom', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('isolated_local_escape', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('isolated_escape_body_bounds', default_value=''),
        DeclareLaunchArgument('nav_composition', default_value='True'),
        DeclareLaunchArgument('forward_vision', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('vision_slowdown', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('nav_vision_weights', default_value=''),
        DeclareLaunchArgument('wheel_kinematics_file', default_value=''),
        OpaqueFunction(function=_setup),
    ])
