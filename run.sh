#!/usr/bin/env bash
set -e
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export REPAIR_REPO="$repo"
export REPAIR_PROJECT_ROOT="$repo"
export REPAIR_CONFIG_DIR="$(realpath -m -- "${REPAIR_CONFIG_DIR:-$repo/repair_common/config}")"
printf '[System V2] Common config: %s\n' "$REPAIR_CONFIG_DIR"
cd "$repo"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-136}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE-$repo/fastdds_whitelist.xml}"
case "${1:-}" in
  build) shift; exec "$repo/setup.sh" "$@" ;;
  check)
    shift
    if [ "${1:-}" = "--runtime" ]; then
      shift
      source /opt/ros/jazzy/setup.bash
      source "${REPAIR_BUILD_DIR:-$repo/.v2-build}/install/local_setup.bash"
      exec python3 tools/system_v2/runtime_check.py "$@"
    fi
    exec python3 tools/system_v2/preflight.py "$@"
    ;;
  final-demo)
    shift
    source /opt/ros/jazzy/setup.bash
    overlay="${REPAIR_BUILD_DIR:-$repo/.v2-build}/install"
    if [ -f "$overlay/local_setup.bash" ]; then
      source "$overlay/local_setup.bash"
    fi
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    exec python3 tools/demo/run_final_demo.py "$@"
    ;;
  sim|--help|-h|'') ;;
  *)
    source /opt/ros/jazzy/setup.bash
    overlay="${REPAIR_BUILD_DIR:-$repo/.v2-build}/install"
    if [ -f "$overlay/local_setup.bash" ]; then
      source "$overlay/local_setup.bash"
    fi
    ;;
esac
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
exec python3 tools/system_v2/run.py "$@"
