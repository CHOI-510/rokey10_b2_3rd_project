#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=145
export ROS_LOG_DIR=/tmp/repair-robot-recovery-smoke/ros-log
export REPAIR_SMOKE_DIR=/tmp/repair-robot-recovery-smoke
./test.sh --smoke
