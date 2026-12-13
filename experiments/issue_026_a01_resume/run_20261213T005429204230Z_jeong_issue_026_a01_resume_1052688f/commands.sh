#!/usr/bin/env bash
timeout -s INT -k 25 380 bash -c '
set -eo pipefail
export ROS_DOMAIN_ID=165 ROS_HOME="$1/ros" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
export PYTEST_ADDOPTS="-o cache_dir=$1/final-cache --basetemp=$1/final-pytest"
export REPAIR_SMOKE_DIR="$1/smoke-v6" CUDA_VISIBLE_DEVICES=
source /opt/ros/jazzy/setup.bash
colcon --log-base "$1/final-build-log" build --base-paths "$PWD" --build-base "$1/build" --install-base "$1/install" --packages-select repair_database
source "$1/install/setup.bash"
bash test.sh --smoke
' bash /home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/native
