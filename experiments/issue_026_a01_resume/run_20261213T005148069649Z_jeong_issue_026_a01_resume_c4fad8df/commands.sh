#!/usr/bin/env bash
bash -c '
set -eo pipefail
export ROS_DOMAIN_ID=165 ROS_HOME="$1/ros" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
export PYTEST_ADDOPTS="-o cache_dir=$1/cache --basetemp=$1/pytest"
source /opt/ros/jazzy/setup.bash
colcon --log-base "$1/build-log" build --base-paths "$PWD" --build-base "$1/build" --install-base "$1/install" --packages-up-to repair_bringup
source "$1/install/setup.bash"
bash test.sh
' bash /home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/native
