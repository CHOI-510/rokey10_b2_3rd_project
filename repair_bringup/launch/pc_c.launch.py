"""PC C (비전 노트북) · Detect 서버 1개

  ros2 launch repair_bringup pc_c.launch.py [use_fake:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    fake = LaunchConfiguration('use_fake')
    return LaunchDescription([
        DeclareLaunchArgument('use_fake', default_value='false'),
        DeclareLaunchArgument('weights', default_value=''),
        DeclareLaunchArgument('toolbox_weights', default_value=''),
        DeclareLaunchArgument('retail_weights', default_value=''),
        DeclareLaunchArgument('stock_box_weights', default_value=''),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('depth_fallback', default_value='off'),
        Node(package='repair_vision', executable='detect_server', output='screen',
             prefix=[EnvironmentVariable('REPAIR_VISION_PYTHON', default_value='')],
             parameters=[{'use_sim_time': True, 'weights': LaunchConfiguration('weights'),
                          'toolbox_weights': LaunchConfiguration('toolbox_weights'),
                          'retail_weights': LaunchConfiguration('retail_weights'),
                          'stock_box_weights': LaunchConfiguration('stock_box_weights'),
                          'device': LaunchConfiguration('device'),
                          'depth_fallback': ParameterValue(LaunchConfiguration('depth_fallback'), value_type=str)}],
             condition=UnlessCondition(fake)),
        Node(package='repair_vision', executable='fake_detect_server', output='screen',
             condition=IfCondition(fake)),
    ])
