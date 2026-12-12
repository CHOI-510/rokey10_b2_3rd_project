#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/eunjeong/3rd_project_ws && colcon build --symlink-install --packages-up-to repair_bringup && source install/setup.bash && ros2 pkg executables repair_navigation | grep -E "wheel_odometry|odom_compare"'
