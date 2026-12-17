from pathlib import Path
import json
import runpy

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

from repair_common.map_layout import build
from repair_openrmf.config import config_dir
from repair_openrmf.rmf_graph import load


def generate_launch_description():
    path = Path(get_package_share_directory('repair_bringup')) / 'launch/pc_b.launch.py'
    control_launch = runpy.run_path(str(path))['control_launch']
    arguments = [
        DeclareLaunchArgument('rmf_allowed_waypoints', default_value='', description='rmf 전용 · 보통 rmf.launch.py 가 채운다'),
        DeclareLaunchArgument('rmf_pose_source', default_value='amcl', description='amcl(Fake) · tf(Isaac · 실주행)'),
        DeclareLaunchArgument('rmf_zone_lanes', default_value='false',
                              description='L3-A · rmf.launch.py zone_lanes:=true 가 채운다 (adapter 가 lane 을 닫을 수 있을 때만)'),
        DeclareLaunchArgument('rmf_timeout_sec', default_value='300.0',
                              description='rmf 전용 · 관제 RMF 대기 한도(초, wall clock) · rmf.launch.py 는 600 을 넘긴다'),
        DeclareLaunchArgument('rmf_allocator', default_value='own', description='L3-B · rmf.launch.py allocator:= 가 채운다'),
        DeclareLaunchArgument('rmf_cooperative', default_value='false',
                              description='L3-C · rmf.launch.py cooperative:=true 가 채운다 (RMF 집결 → 협동 실행기)'),
    ]
    parameters = {
                          'rmf_pose_source': LaunchConfiguration('rmf_pose_source'),
                          'rmf_timeout_sec': ParameterValue(LaunchConfiguration('rmf_timeout_sec'), value_type=float),
                          'rmf_zone_lanes': ParameterValue(LaunchConfiguration('rmf_zone_lanes'), value_type=bool),
                          'rmf_allocator': LaunchConfiguration('rmf_allocator'),
                          'rmf_cooperative': ParameterValue(LaunchConfiguration('rmf_cooperative'), value_type=bool),
                          'rmf_allowed_waypoints': ParameterValue(
                              LaunchConfiguration('rmf_allowed_waypoints'), value_type=str),
    }
    topology = load(config_dir() / 'rmf_topology.yaml')
    return control_launch('repair_openrmf', arguments, parameters, json.dumps(build(topology=topology)))
