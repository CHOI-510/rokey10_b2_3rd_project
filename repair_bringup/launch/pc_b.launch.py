"""PC B (관제 노트북) · 관제 + 관리자 GUI(PyQt) + 작업자 웹(태블릿)

  ros2 launch repair_bringup pc_b.launch.py                    # 관제 + PyQt + CCTV 웹 (http://<PC B IP>:8080)
  ros2 launch repair_bringup pc_b.launch.py web:=false         # 웹을 끌 때
  ros2 launch repair_bringup pc_b.launch.py web:=true web_port:=8090   # 포트가 겹칠 때
  ros2 launch repair_bringup pc_b.launch.py gui:=false web:=true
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


def control_launch(control_package="repair_control", extra_arguments=(), extra_parameters=None, map_json=""):
    web_launch = os.path.join(get_package_share_directory('repair_web'), 'launch', 'web.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('cooperative_transport', default_value='false'),
        DeclareLaunchArgument('move_backend', default_value='reservations'),
        DeclareLaunchArgument('runtime_preflight', default_value='false'),
        DeclareLaunchArgument('toolbox_staged', default_value='false'),
        DeclareLaunchArgument('toolbox_direct_approach', default_value='false'),
        DeclareLaunchArgument('toolbox_supply_only', default_value='false'),
        DeclareLaunchArgument('toolbox_batch_cleanup', default_value='false'),
        DeclareLaunchArgument('apply_demo_inventory', default_value='false',
                              description='true 면 시작할 때 시연 재고(inventory.yaml demo)를 1회 반영 · 기본은 기존 DB 재고 유지'),
        DeclareLaunchArgument('stock_validation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('equipment_start', default_value='',
                              description='시작할 때 장비가 이미 있는 위치 EQUIPMENT:PLACE (쉼표) · 시연 지름길'),
        DeclareLaunchArgument('preloaded_handoffs', default_value='',
                              description='시작할 때 이미 인계된 것으로 기록할 WORKPLACE:ITEM (쉼표) · 시연 지름길'),
        DeclareLaunchArgument('real_mode', default_value='false', description='true 면 provisional 좌표 이동 거절'),
        DeclareLaunchArgument('capabilities_profile', default_value='real', choices=['real', 'fake', 'fake_slots', 'isaac_slots']),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/repair.db')),
        DeclareLaunchArgument('robots', default_value='', description='가동 로봇 (쉼표) · 비우면 robots.yaml 전부'),
        *extra_arguments,
        Node(package=control_package, executable='control_node', output='screen',
             parameters=[{'move_backend': LaunchConfiguration('move_backend'),
                          'cooperative_transport': LaunchConfiguration('cooperative_transport'),
                          'db_path': LaunchConfiguration('db_path'),
                          'runtime_preflight': ParameterValue(LaunchConfiguration('runtime_preflight'), value_type=bool),
                          'toolbox_staged': ParameterValue(LaunchConfiguration('toolbox_staged'), value_type=bool),
                          'toolbox_direct_approach': ParameterValue(LaunchConfiguration('toolbox_direct_approach'), value_type=bool),
                          'toolbox_batch_cleanup': ParameterValue(LaunchConfiguration('toolbox_batch_cleanup'), value_type=bool),
                          'toolbox_supply_only': ParameterValue(LaunchConfiguration('toolbox_supply_only'), value_type=bool),
                          'apply_demo_inventory': ParameterValue(LaunchConfiguration('apply_demo_inventory'), value_type=bool),
                          'stock_validation': ParameterValue(LaunchConfiguration('stock_validation'), value_type=bool),
                          'preloaded_handoffs': ParameterValue(LaunchConfiguration('preloaded_handoffs'), value_type=str),
                          'equipment_start': ParameterValue(LaunchConfiguration('equipment_start'), value_type=str),
                          'real_mode': ParameterValue(LaunchConfiguration('real_mode'), value_type=bool),
                          'capabilities_profile': LaunchConfiguration('capabilities_profile'),
                          'robots': LaunchConfiguration('robots'), **(extra_parameters or {})}]),
        Node(package='repair_gui', executable='worker_gui', output='screen',
             parameters=[{'db_path': LaunchConfiguration('db_path'),
                          'map_json': ParameterValue(map_json, value_type=str)}],     # DB · 통계 화면 (읽기 전용)
             condition=IfCondition(LaunchConfiguration('gui'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(web_launch),
                                 launch_arguments={'http_port': LaunchConfiguration('web_port'), 'map_json': map_json}.items(),
                                 condition=IfCondition(LaunchConfiguration('web'))),
    ])


def generate_launch_description():
    return control_launch()
