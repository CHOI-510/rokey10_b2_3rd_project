#!/usr/bin/env bash
# Pass an isolated runtime directory followed by optional pytest arguments.
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
runtime=$(realpath -m "${1:?usage: run.sh RUNTIME_DIR [pytest arguments...]}")
shift
mkdir -p "$runtime/ros"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH RMW_IMPLEMENTATION
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=218 ROS_HOME="$runtime/ros" ROS_LOG_DIR="$runtime/ros"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST QT_QPA_PLATFORM=offscreen
export XDG_DATA_HOME="$runtime/gui-data"
export REPAIR_CONFIG_DIR="$repo/repair_common/config"
export PYTHONPATH="$repo/repair_control:$repo/repair_control/test:$repo/repair_common:$repo/repair_database:$repo/repair_gui:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
colcon --log-base "$runtime/build-logs" build --base-paths "$repo/repair_interfaces" \
    --build-base "$runtime/build" --install-base "$runtime/install" --packages-select repair_interfaces
source "$runtime/install/local_setup.bash"
cd "$repo"
if [ "$#" -eq 0 ]; then
    set -- -q tools/b02_recovery/test_faults.py
fi
/usr/bin/python3 -m pytest -p no:cacheprovider "$@"
