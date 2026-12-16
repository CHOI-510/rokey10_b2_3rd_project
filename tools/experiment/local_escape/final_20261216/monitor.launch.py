"""Launch only the additional Collision Monitor for the standalone test."""

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    return LaunchDescription([
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='escape_collision_monitor', namespace='robot1', remappings=remaps,
             parameters=[str(Path(__file__).with_name('collision_monitor.yaml'))]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_escape', namespace='robot1',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['escape_collision_monitor']}]),
    ])
