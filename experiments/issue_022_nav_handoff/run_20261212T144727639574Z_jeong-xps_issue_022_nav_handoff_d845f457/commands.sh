#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/eunjeong/3rd_project_ws && colcon build --symlink-install && source install/setup.bash && ros2 pkg prefix repair_control && ros2 pkg prefix repair_navigation && ros2 pkg prefix repair_bringup'
