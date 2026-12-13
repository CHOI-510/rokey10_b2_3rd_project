#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/eunjeong/3rd_project_ws/install/setup.bash && unset FASTRTPS_DEFAULT_PROFILES_FILE && export ROS_DOMAIN_ID=156 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/repair_pr30_roslogs REPAIR_SMOKE_DIR=/tmp/repair_pr30_smoke_escalated && ros2 pkg prefix repair_control && ./test.sh --smoke'
