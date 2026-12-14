#!/usr/bin/env bash
set -eo pipefail
cd /run-d10
colcon build --base-paths /source/repair_interfaces > build.log 2>&1
source install/setup.bash
export REPAIR_CONFIG_DIR=/source/repair_common/config
export PYTHONPATH="/source/repair_control:/source/repair_database:/source/repair_common:/dependencies:${PYTHONPATH:-}"
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true; wait "${pids[@]}" 2>/dev/null || true' EXIT
ros2 run rmf_traffic_ros2 rmf_traffic_schedule > schedule.log 2>&1 & pids+=("$!")
ros2 run rmf_task_ros2 rmf_task_dispatcher > dispatcher.log 2>&1 & pids+=("$!")
timeout --signal=INT 100 python3 -u /source/tools/d10/verify_live.py
