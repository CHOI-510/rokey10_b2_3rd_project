"""PC B (관제 노트북) · 관제 + 관리자 GUI(PyQt) + 작업자 웹(태블릿)

  ros2 launch repair_bringup pc_b.launch.py                    # 관제 + PyQt
  ros2 launch repair_bringup pc_b.launch.py web:=true          # + 웹 (http://<PC B IP>:8080)
  ros2 launch repair_bringup pc_b.launch.py web:=true web_port:=8090   # 포트가 겹칠 때
  ros2 launch repair_bringup pc_b.launch.py gui:=false web:=true
  ros2 launch repair_bringup pc_b.launch.py move_backend:=rmf db_path:=/tmp/test.db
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
        DeclareLaunchArgument('web', default_value='false'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('cooperative_transport', default_value='false'),
        DeclareLaunchArgument('move_backend', default_value='reservations'),
        DeclareLaunchArgument('rmf_allowed_waypoints', default_value=''),
        DeclareLaunchArgument('rmf_waypoints', default_value='', description='장소:RMF waypoint,... (이름이 다를 때)'),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/repair.db')),
        DeclareLaunchArgument('robots', default_value='', description='가동 로봇 (쉼표) · 비우면 robots.yaml 전부'),
        DeclareLaunchArgument('rmf_transit_mode', default_value='single'),
        DeclareLaunchArgument('rmf_fake_partitions', default_value='{}'),
        DeclareLaunchArgument('rmf_pose_source', default_value='amcl', description='amcl(Fake) · tf(Isaac · 실주행)'),
        Node(package='repair_control', executable='control_node', output='screen',
             parameters=[{'move_backend': LaunchConfiguration('move_backend'),
                          'cooperative_transport': LaunchConfiguration('cooperative_transport'),
                          'db_path': LaunchConfiguration('db_path'),
                          'rmf_pose_source': LaunchConfiguration('rmf_pose_source'),
                          'rmf_allowed_waypoints': ParameterValue(
                              LaunchConfiguration('rmf_allowed_waypoints'), value_type=str),
                          'rmf_transit_mode': LaunchConfiguration('rmf_transit_mode'),
                          'rmf_fake_partitions': ParameterValue(LaunchConfiguration('rmf_fake_partitions'),
                                                               value_type=str),
                          'rmf_waypoints': ParameterValue(LaunchConfiguration('rmf_waypoints'), value_type=str),
                          'robots': LaunchConfiguration('robots')}]),
        Node(package='repair_gui', executable='worker_gui', output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(web_launch),
                                 launch_arguments={'http_port': LaunchConfiguration('web_port')}.items(),
                                 condition=IfCondition(LaunchConfiguration('web'))),
    ])
