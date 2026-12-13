#!/usr/bin/env bash
bash -lc 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=137; python3 tools/experiment/monitor_isaac_two_robot.py --duration 300'
