"""PC A (Isaac GPU 노트북) · robots.yaml 의 로봇마다 robot.launch.py 를 한 번씩.
장비 서버도 함께 뜬다(equipment 기본 true · Isaac bridge · use_fake:=true 면 fake).
Isaac Sim 자체는 isaacpjt/repair_shop/run_isaac.sh 로 따로 실행한다.

  ros2 launch repair_bringup pc_a.launch.py [use_fake:=true] [fake_nav:=true] [fake_manip:=true] [equipment:=false]
  ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2     # 1차: 출동하는 2대만 Nav2 · 팔 (3 · 4 는 Isaac 에 spawn 만)
"""
import json
import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from repair_common.config_loader import load_robots


def generate_launch_description():
    robot_launch = os.path.join(get_package_share_directory('repair_bringup'), 'launch', 'robot.launch.py')
    equipment_launch = os.path.join(get_package_share_directory('repair_equipment'),
                                    'launch', 'fake_equipment.launch.py')
    args = ('use_fake', 'fake_nav', 'fake_manip', 'manip_task', 'toolbox_slot_execution', 'encounter_yield',
            'sensor_odom', 'wheel_kinematics_file', 'use_sim_time', 'scan_refine', 'terminal_recovery',
            'require_sim_mode', 'sensor_freshness_sec', 'lidar_icp',
            'nav2_params_file', 'move_to_params_file', 'nav_profile', 'isolated_local_escape',
            'isolated_escape_body_bounds', 'forward_vision', 'vision_slowdown', 'nav_vision_weights')

    def robots(context):
        all_ids = list(load_robots()['robots'])
        want = [s.strip() for s in LaunchConfiguration('robots').perform(context).split(',') if s.strip()]
        unknown = [r for r in want if r not in all_ids]
        if unknown:
            raise RuntimeError(f'robots.yaml 에 없는 로봇: {unknown}')
        if len(want) != len(set(want)):
            raise RuntimeError(f'중복 로봇 ID: {want}')
        selected = want or list(load_robots().get('active') or all_ids)
        if LaunchConfiguration('isolated_local_escape', default='false').perform(context) == 'true' and (not selected or any(r not in ('robot1', 'robot2', 'robot3') for r in selected)):
            raise RuntimeError('isolated_local_escape supports robot1, robot2 and robot3')
        out = []
        fake_nav = (LaunchConfiguration('fake_nav', default='').perform(context)
                    or LaunchConfiguration('use_fake', default='false').perform(context)).lower() == 'true'
        ey_arg = LaunchConfiguration('encounter_yield', default='').perform(context).lower()
        encounter_on = (ey_arg == 'true') or (ey_arg == '' and not fake_nav and len(selected) >= 2)
        if encounter_on:
            verified_arg = LaunchConfiguration('encounter_safety_verified', default='').perform(context).lower()
            verified = verified_arg != 'false'
            if not verified or fake_nav or len(selected) < 2:
                raise RuntimeError('양보 기능에는 안전 검증과 실제 Nav2 로봇 2대 이상이 필요합니다.')
            override = LaunchConfiguration('nav2_params_file', default='').perform(context)
            profile = LaunchConfiguration('nav_profile', default='baseline').perform(context)
            default_params = 'nav2_validated_forward.yaml' if profile == 'baseline' else 'nav2_params.yaml'
            nav_share = Path(get_package_share_directory('repair_navigation'))
            params_path = Path(override) if override else (nav_share / 'params' / default_params)
            params = yaml.safe_load(params_path.read_text(encoding='utf-8'))
            monitor = params['collision_monitor']['ros__parameters']
            if not monitor['Stop']['enabled'] or not monitor['scan']['enabled'] or monitor['source_timeout'] <= 0:
                raise RuntimeError('Collision Monitor 정지 및 센서 단절 보호를 먼저 복구해야 합니다.')
            local = params['local_costmap']['local_costmap']['ros__parameters']
            footprint = yaml.safe_load(local['footprint'])
            base_hl = max(abs(x) for x, _ in footprint)
            base_hw = max(abs(y) for _, y in footprint)
            footprints = {rid: [base_hl, base_hw] for rid in selected}
            if 'robot3' in selected:
                r3_path = nav_share / 'params/multi_robot/robot3_safety.yaml'
                if r3_path.is_file():
                    r3_poly = yaml.safe_load(r3_path.read_text(encoding='utf-8'))['footprint_m']
                    footprints['robot3'] = [max(abs(x) for x, _ in r3_poly), max(abs(y) for _, y in r3_poly)]
            out.append(Node(package='repair_navigation', executable='encounter_coordinator', output='screen',
                            parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time', default='true'), value_type=bool),
                                         'robots': selected,
                                         'safety_verified': verified,
                                         'half_length': base_hl,
                                         'half_width': base_hw,
                                         'robot_footprints': json.dumps(footprints)}]))
        esc_arg = LaunchConfiguration('isolated_local_escape', default='').perform(context).lower()
        sensor_on = (LaunchConfiguration('sensor_odom', default='').perform(context) or str(not fake_nav)).lower() == 'true'
        bounds_arg = LaunchConfiguration('isolated_escape_body_bounds', default='').perform(context)
        for rid in selected:
            la = {'ns': rid}
            la.update({a: LaunchConfiguration(a, default='') for a in args})
            la['encounter_yield'] = 'true' if encounter_on else 'false'
            if rid == 'robot3':
                esc_on = False
            elif esc_arg in ('true', 'false'):
                esc_on = esc_arg == 'true'
            else:
                esc_on = bool(not fake_nav and sensor_on and encounter_on and rid in ('robot1', 'robot2'))
            la['isolated_local_escape'] = 'true' if esc_on else 'false'
            if esc_on and not bounds_arg:
                nav_share_r = Path(get_package_share_directory('repair_navigation'))
                m_yaml = nav_share_r / f'params/multi_robot/{rid}_move_to.yaml'
                if m_yaml.is_file():
                    m_doc = yaml.safe_load(m_yaml.read_text(encoding='utf-8')) or {}
                    m_bounds = ((m_doc.get(f'/{rid}/move_to_server') or {}).get('ros__parameters') or {}).get(
                        'isolated_escape_body_bounds')
                    if m_bounds:
                        la['isolated_escape_body_bounds'] = json.dumps(m_bounds)
            out.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(robot_launch), launch_arguments=la.items()))
        if LaunchConfiguration('cooperative_transport').perform(context).lower() == 'true':
            use_fake = LaunchConfiguration('use_fake').perform(context).lower() == 'true'
            if use_fake:
                out.append(Node(package='repair_control', executable='fake_cooperative_executor', output='screen'))
            else:
                out.append(Node(package='repair_manipulator', executable='cooperative_bridge_server', output='screen'))
        return out

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('scan_refine', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('terminal_recovery', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('lidar_icp', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('nav_profile', default_value='baseline', choices=['baseline', 'anticipatory']),
        DeclareLaunchArgument('nav2_params_file', default_value=''),
        DeclareLaunchArgument('move_to_params_file', default_value=''),
        DeclareLaunchArgument('use_fake', default_value='false'),
        DeclareLaunchArgument('fake_nav', default_value=''),
        DeclareLaunchArgument('fake_manip', default_value=''),
        DeclareLaunchArgument('toolbox_slot_execution', default_value='false'),
        DeclareLaunchArgument('manip_task', default_value='false'),
        DeclareLaunchArgument('encounter_yield', default_value=''),
        DeclareLaunchArgument('encounter_safety_verified', default_value=''),
        DeclareLaunchArgument('require_sim_mode', default_value='true'),
        DeclareLaunchArgument('sensor_freshness_sec', default_value='0.35'),
        DeclareLaunchArgument('sensor_odom', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('isolated_local_escape', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('isolated_escape_body_bounds', default_value=''),
        DeclareLaunchArgument('forward_vision', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('vision_slowdown', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('nav_vision_weights', default_value=''),
        DeclareLaunchArgument('wheel_kinematics_file', default_value=''),
        DeclareLaunchArgument('robots', default_value='', description='쉼표로 구분 · 비우면 robots.yaml active (robot1,2,3)'),
        DeclareLaunchArgument('cooperative_transport', default_value='false',
                              description='두 로봇 범퍼 협동 운반 브리지 서버 실행 여부'),
        DeclareLaunchArgument('equipment', default_value='true', description='장비 서버(Isaac bridge) 함께 실행'),
        OpaqueFunction(function=robots),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(equipment_launch),
            condition=IfCondition(LaunchConfiguration('equipment')),
            launch_arguments={'real': PythonExpression([
                "'' if '", LaunchConfiguration('use_fake'),
                "'.lower() == 'true' else 'lift_1,lift_2,car_1,car_2'"])}.items()),
    ])
