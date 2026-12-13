#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_navigation:$PYTHONPATH" ROS_DOMAIN_ID=158 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && python3 "${EXPERIMENT_RUN_DIR}/config/repair-drive-dds-processes.py"'
