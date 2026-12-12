"""Run two-robot Nav2 integration with experimental local yield disabled by default."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pc_a = Path(get_package_share_directory('repair_bringup')) / 'launch' / 'pc_a.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1,robot2'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pc_a)),
            launch_arguments={
                'robots': LaunchConfiguration('robots'),
                # PR #30 local yield is two-robot only and has not passed GPU safety validation.
                'encounter_yield': 'false',
                'encounter_safety_verified': 'false',
            }.items(),
        ),
    ])
