#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && ./test.sh && PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test/test_wheel_kinematics.py && python3 -m py_compile repair_navigation/repair_navigation/wheel_kinematics.py repair_navigation/repair_navigation/wheel_odometry.py repair_bringup/launch/robot.launch.py repair_bringup/launch/pc_a.launch.py'
