#!/usr/bin/env bash
set -e
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$repo"
case "${1:-}" in
  build) shift; exec "$repo/setup.sh" "$@" ;;
  check) shift; exec python3 tools/system_v2/preflight.py "$@" ;;
  sim|--help|-h|'') ;;
  *)
    source /opt/ros/jazzy/setup.bash
    overlay="${REPAIR_BUILD_DIR:-$repo/.v2-build}/install"
    if [ -f "$overlay/local_setup.bash" ]; then
      source "$overlay/local_setup.bash"
    fi
    ;;
esac
export REPAIR_REPO="$repo"
export REPAIR_PROJECT_ROOT="$repo"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
exec python3 tools/system_v2/run.py "$@"
