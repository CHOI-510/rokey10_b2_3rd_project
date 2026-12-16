#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/rokey/verify_control_ws/install/setup.bash && export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=139 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp && bash tools/experiment/run_cooperative_smoke.sh'
