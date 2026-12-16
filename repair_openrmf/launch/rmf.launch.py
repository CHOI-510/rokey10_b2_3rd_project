"""PC B · 이동만 Open-RMF 로 (move_backend:=rmf) · robot1 · robot2. 사용법은 docs/RMF_RUNBOOK.md

  ros2 launch repair_openrmf rmf.launch.py                                      # 실주행 · Isaac (TF 위치 · live graph)
  ros2 launch repair_openrmf rmf.launch.py profile:=fake db_path:=/tmp/rmf.db    # Fake 주행 (amcl 위치 · 전체 graph)
  ros2 launch repair_openrmf rmf.launch.py robots:=robot1,robot2,robot3,robot4   # 대수 지정 (PC A 의 robots 와 같게)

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
from repair_openrmf.config import config_dir
from repair_openrmf.rmf_graph import generate, load

DEFAULT_ROBOTS = 'robot1,robot2'


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    robots = [r.strip() for r in arg('robots').split(',') if r.strip()]
    if not robots or len(set(robots)) != len(robots):
        raise ValueError(f'robots 는 중복 없는 쉼표 목록: {arg("robots")}')
    profile = arg('profile')
    if profile not in ('live', 'fake'):
        raise ValueError('profile 은 live 또는 fake')
    try:
        rmf_timeout = float(arg('rmf_timeout_sec'))
    except ValueError:
        raise ValueError(f'rmf_timeout_sec 는 숫자(초): {arg("rmf_timeout_sec")}') from None
    if rmf_timeout <= 0:
        raise ValueError('rmf_timeout_sec 는 0 보다 커야 함')
    fake = profile == 'fake'
    common = Path(_config_dir())
    navigation = Path(get_package_share_directory('repair_navigation'))
    graph_dir = Path(arg('graph_dir')).expanduser()
    db_path = os.path.abspath(os.path.expanduser(arg('db_path')))
    required = ['repair_rmf', 'rmf_traffic_ros2', 'rmf_task_msgs']
    if arg('allocator') == 'rmf_bid':
        required.append('rmf_task_ros2')
    for package in required:
        get_package_share_directory(package)
    manifest = generate(common, navigation / 'maps/shop_collision.yaml', navigation / 'params/nav2_params.yaml',
                        graph_dir, robot_ids=robots)
    allowed = manifest['public_destinations' if fake else 'live_allowlist']
    zone_lanes_file = ''
    if arg('zone_lanes').lower() in ('true', '1'):
        candidate = graph_dir / f'{"fake" if fake else "live"}.zone_lanes.yaml'
        if candidate.exists():
            zone_lanes_file = str(candidate)
        else:
            print(f'[rmf.launch] 경고: zone_lanes:=true 인데 {candidate.name} 없음 → lane closure 끔')
    policy = load(config_dir() / 'rmf_policy.yaml')
    cooperative = 'true' if arg('cooperative').lower() in ('true', '1') else 'false'
    sim = not fake
    allocator = arg('allocator')
    if allocator not in ('own', 'rmf_bid'):
        raise ValueError('allocator 는 own 또는 rmf_bid')
    bidding = allocator == 'rmf_bid'          # L3-B: Dispatcher 입찰 · adapter 입찰 참가 · 관제 입찰 배정
    pose_source = 'amcl' if fake else 'tf'
    pc_b = Path(get_package_share_directory('repair_openrmf')) / 'launch/control.launch.py'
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
            'robots': ','.join(robots), 'allow_concurrent_motion': True, 'ownership_db': db_path,
            'pose_source': pose_source, 'use_sim_time': sim, 'goal_timeout_sec': 180.0,
            'zone_lanes_file': zone_lanes_file, 'accept_dispatched_tasks': bidding,
            'move_mode_enabled': arg('move_mode').lower() in ('true', '1')}]),
        *([Node(package='rmf_task_ros2', executable='rmf_task_dispatcher', output='screen', parameters=[{
            'bidding_time_window': float(policy['dispatcher']['bidding_time_window']), 'use_sim_time': sim}])]
          if bidding else []),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pc_b)),
            launch_arguments={'move_backend': 'rmf', 'robots': ','.join(robots), 'db_path': db_path,
                              'rmf_pose_source': pose_source, 'rmf_allowed_waypoints': ','.join(allowed),
                              'rmf_timeout_sec': str(rmf_timeout),
                              'rmf_zone_lanes': 'true' if zone_lanes_file else 'false', 'rmf_allocator': allocator,
                              'cooperative_transport': cooperative, 'rmf_cooperative': cooperative,
                              'real_mode': (arg('real_mode') or ('false' if fake else 'true')).lower(), 'capabilities_profile': 'fake' if fake else 'real',
                              'gui': arg('gui'), 'web': arg('web')}.items(),
            condition=IfCondition(LaunchConfiguration('control'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='live', description='live(Isaac · 실주행) · fake'),
        DeclareLaunchArgument('real_mode', default_value='',
                              description='provisional(추정) 좌표 이동 거절 · 비우면 live=true · fake=false'),
        DeclareLaunchArgument('robots', default_value=DEFAULT_ROBOTS,
                              description='RMF fleet 로봇 (쉼표 구분) · PC A 의 robots 와 같게 · 충전소가 서로 달라야 함'),
        DeclareLaunchArgument('discovery_range', default_value='',
                              description='ROS_AUTOMATIC_DISCOVERY_RANGE · 비우면 터미널 환경 그대로'),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/repair.db')),
        DeclareLaunchArgument('graph_dir', default_value=os.path.expanduser('~/.ros/rmf_graph')),
        DeclareLaunchArgument('move_mode', default_value='true',
                              description='adapter 가 MoveTo.mode(TRANSIT/FINAL)를 채워 보낸다 · 기본 켜짐'),
        DeclareLaunchArgument('zone_lanes', default_value='false',
                              description='L3-A: 장비 구역 잠금 → RMF lane closure (adapter 매핑 파일 + 관제 발행 · 기본 꺼짐)'),
        DeclareLaunchArgument('rmf_timeout_sec', default_value='600',
                              description='관제가 RMF 도착을 기다리는 한도(초 · wall clock). 3대 이상 교통 대기·우회용 · rmf_backend 기본은 300'),
        DeclareLaunchArgument('allocator', default_value='own',
                              description='L3-B: own(관제 Allocator) · rmf_bid(로봇 1대 작업을 RMF Dispatcher 입찰로)'),
        DeclareLaunchArgument('cooperative', default_value='false',
                              description='L3-C: 협동 운반을 RMF 모드에서 허용 (RMF 집결 → 실행기 · PC A cooperative_transport:=true 필요)'),
        DeclareLaunchArgument('control', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('web', default_value='false'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', LaunchConfiguration('discovery_range'),
                               condition=IfCondition(PythonExpression(
                                   ["'", LaunchConfiguration('discovery_range'), "' != ''"]))),
        OpaqueFunction(function=setup),
    ])
