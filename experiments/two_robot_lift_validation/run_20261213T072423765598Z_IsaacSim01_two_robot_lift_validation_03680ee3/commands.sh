#!/usr/bin/env bash
bash -lc 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=137; isaacpjt/repair_shop/run_isaac.sh --robots robot1,robot2 --physics-lidar --play-on-start'
