#!/usr/bin/env bash
# Source from a new shell: source tools/l2_validation/env.sh RUN_DIR [INSTALL]
if [[ $# -lt 1 || $# -gt 2 ]]; then
    echo 'usage: source tools/l2_validation/env.sh RUN_DIR [INSTALL]' >&2
    return 2
fi
_l2_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)" || return
_l2_dir="$(realpath -m -- "$1")" || return
if [[ -e "$_l2_dir" || -L "$_l2_dir" ]]; then
    echo 'use a new RUN_DIR' >&2
    return 2
fi
mkdir -m 700 -- "$_l2_dir.ros" || return
source /opt/ros/jazzy/setup.bash || return
if [[ $# -eq 2 ]]; then
    source "$2/setup.bash" || return
fi
export ROS_HOME="$_l2_dir.ros" ROS_LOG_DIR="$_l2_dir.ros/log"
export ROS_DOMAIN_ID=164 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp CUDA_VISIBLE_DEVICES=""
export FASTRTPS_DEFAULT_PROFILES_FILE="$_l2_root/config/fastdds_loopback.xml"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
unset _l2_root _l2_dir
