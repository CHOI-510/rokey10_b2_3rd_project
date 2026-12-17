#!/usr/bin/env bash
# Read-only checks for an existing V2 installation. Does not run Isaac or build.
set -eo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo"
role="${1:-}"
case "$role" in
  gpu-a|ops) shift ;;
  *) echo "Usage: bash tools/training_handoff/check_host.sh gpu-a|ops [toolbox retail navigation seg13 bumper]" >&2
     exit 2 ;;
esac

source /opt/ros/jazzy/setup.bash
overlay="${REPAIR_BUILD_DIR:-$repo/.v2-build}/install"
source "$overlay/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:?Set the same ROS_DOMAIN_ID on all hosts}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$repo/fastdds_whitelist.xml}"
if [[ "$ROS_DISTRO" != jazzy || "$RMW_IMPLEMENTATION" != rmw_fastrtps_cpp ]]; then
    echo 'Expected Jazzy and rmw_fastrtps_cpp for the V2 Isaac bridge' >&2
    exit 1
fi
for package in repair_bringup repair_common repair_interfaces repair_navigation_vision; do
    prefix="$(ros2 pkg prefix "$package")"
    case "$(realpath "$prefix")/" in
      "$(realpath "$overlay")/"*) printf '%s %s\n' "$package" "$prefix" ;;
      *) echo "FAIL $package from another overlay: $prefix" >&2; exit 1 ;;
    esac
done
printf 'DDS domain=%s RMW=%s discovery=%s\n' \
    "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "${ROS_AUTOMATIC_DISCOVERY_RANGE:-default}"
sha256sum "$FASTRTPS_DEFAULT_PROFILES_FILE" "$repo/fastdds_whitelist.xml"
./run.sh check

if [[ "$role" == gpu-a ]]; then
    : "${ISAAC_DIR:?Set ISAAC_DIR to the installed Isaac directory}"
    test -x "$ISAAC_DIR/python.sh"
    test -d "$ISAAC_DIR/exts/isaacsim.ros2.bridge/jazzy/lib"
    if [[ -n "${SENSOR_CONFIG:-}${WHEEL_CONFIG:-}" ]]; then
        : "${SENSOR_CONFIG:?Set the selected Isaac sensor YAML}"
        : "${WHEEL_CONFIG:?Set the selected ROS wheel YAML}"
        python3 - "$SENSOR_CONFIG" "$WHEEL_CONFIG" <<'PY'
import math
from pathlib import Path
import sys
import yaml

sensor, wheel = (yaml.safe_load(Path(path).read_text()) for path in sys.argv[1:])
params = wheel['/**']['ros__parameters']
names = params['wheel_names']
matrix = params['wheel_rate_matrix']
if len(names) != 4 or len(set(names)) != 4 or len(matrix) != 12 or not all(map(math.isfinite, matrix)):
    raise SystemExit('FAIL wheel YAML must define four unique wheels and 12 finite matrix values')
matched = [robot for robot, profile in sensor.items() if profile['wheel_names'] == names]
if not matched:
    raise SystemExit('FAIL no Isaac sensor profile matches the wheel ordering')
print(f'PASS sensor YAML structure and wheel ordering: {", ".join(matched)}')
PY
    fi
fi

if (( $# )); then
    python3 tools/training_handoff/check_models.py "$@"
fi
for profile in "$@"; do
    case "$profile" in
      navigation)
        executable="$(ros2 pkg prefix repair_navigation_vision)/lib/repair_navigation_vision/nav_camera_detector"
        read -r -a interpreter < <(sed -n '1s/^#!//p' "$executable")
        "${interpreter[@]}" -c 'import rclpy, cv_bridge, vision_msgs.msg, torch, ultralytics; print("Navigation Python imports OK")'
        ;;
      toolbox|retail)
        : "${REPAIR_VISION_PYTHON:?Set the installed Jazzy vision Python interpreter path}"
        "$REPAIR_VISION_PYTHON" -c 'import rclpy, cv_bridge, torch, ultralytics; print("Manipulation Python imports OK")'
        ;;
      bumper)
        : "${COBOT3_SEG13_PYTHON:?Set the installed cooperative segmentation Python interpreter path}"
        "$COBOT3_SEG13_PYTHON" -c 'import cv2, torch, ultralytics; print("Bumper Python imports OK")'
        ;;
    esac
done
