"""PC B (관제 노트북) · 관제 + 관리자 GUI(PyQt) + 작업자 웹(태블릿)

  ros2 launch repair_bringup pc_b.launch.py                    # 관제 + PyQt + CCTV 웹 (http://<PC B IP>:8080)
  ros2 launch repair_bringup pc_b.launch.py web:=false         # 웹을 끌 때
  ros2 launch repair_bringup pc_b.launch.py web:=true web_port:=8090   # 포트가 겹칠 때
  ros2 launch repair_bringup pc_b.launch.py gui:=false web:=true
  ros2 launch repair_bringup rmf.launch.py                             # 이동만 Open-RMF (move_backend:=rmf · docs/RMF_RUNBOOK.md)
  ros2 launch repair_bringup pc_b.launch.py robots:=robot1,robot2      # 가동 로봇만 (PC A 의 robots:= 와 같게)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    web_launch = os.path.join(get_package_share_directory('repair_web'), 'launch', 'web.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('cooperative_transport', default_value='false'),
        DeclareLaunchArgument('move_backend', default_value='reservations'),
        DeclareLaunchArgument('rmf_allowed_waypoints', default_value='', description='rmf 전용 · 보통 rmf.launch.py 가 채운다'),
        DeclareLaunchArgument('rmf_pose_source', default_value='amcl', description='amcl(Fake) · tf(Isaac · 실주행)'),
        DeclareLaunchArgument('rmf_zone_lanes', default_value='false',
                              description='L3-A · rmf.launch.py zone_lanes:=true 가 채운다 (adapter 가 lane 을 닫을 수 있을 때만)'),
        DeclareLaunchArgument('rmf_timeout_sec', default_value='300.0',
                              description='rmf 전용 · 관제 RMF 대기 한도(초, wall clock) · rmf.launch.py 는 600 을 넘긴다'),
        DeclareLaunchArgument('rmf_allocator', default_value='own', description='L3-B · rmf.launch.py allocator:= 가 채운다'),
        DeclareLaunchArgument('rmf_cooperative', default_value='false',
                              description='L3-C · rmf.launch.py cooperative:=true 가 채운다 (RMF 집결 → 협동 실행기)'),
        DeclareLaunchArgument('apply_demo_inventory', default_value='false',
                              description='true 면 시작할 때 시연 재고(inventory.yaml demo)를 1회 반영 · 기본은 기존 DB 재고 유지'),
        DeclareLaunchArgument('real_mode', default_value='false', description='true 면 provisional 좌표 이동 거절'),
        DeclareLaunchArgument('capabilities_profile', default_value='real', description='real | fake (capabilities.yaml)'),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/repair.db')),
        DeclareLaunchArgument('robots', default_value='', description='가동 로봇 (쉼표) · 비우면 robots.yaml 전부'),
        Node(package='repair_control', executable='control_node', output='screen',
             parameters=[{'move_backend': LaunchConfiguration('move_backend'),
                          'cooperative_transport': LaunchConfiguration('cooperative_transport'),
                          'db_path': LaunchConfiguration('db_path'),
                          'apply_demo_inventory': ParameterValue(LaunchConfiguration('apply_demo_inventory'), value_type=bool),
                          'real_mode': ParameterValue(LaunchConfiguration('real_mode'), value_type=bool),
                          'capabilities_profile': LaunchConfiguration('capabilities_profile'),
                          'rmf_pose_source': LaunchConfiguration('rmf_pose_source'),
                          'rmf_timeout_sec': ParameterValue(LaunchConfiguration('rmf_timeout_sec'), value_type=float),
                          'rmf_zone_lanes': ParameterValue(LaunchConfiguration('rmf_zone_lanes'), value_type=bool),
                          'rmf_allocator': LaunchConfiguration('rmf_allocator'),
                          'rmf_cooperative': ParameterValue(LaunchConfiguration('rmf_cooperative'), value_type=bool),
                          'rmf_allowed_waypoints': ParameterValue(
                              LaunchConfiguration('rmf_allowed_waypoints'), value_type=str),
                          'robots': LaunchConfiguration('robots')}]),
        Node(package='repair_gui', executable='worker_gui', output='screen',
             parameters=[{'db_path': LaunchConfiguration('db_path')}],     # DB · 통계 화면 (읽기 전용)
             condition=IfCondition(LaunchConfiguration('gui'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(web_launch),
                                 launch_arguments={'http_port': LaunchConfiguration('web_port')}.items(),
                                 condition=IfCondition(LaunchConfiguration('web'))),
    ])
