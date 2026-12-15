#!/bin/bash
set -eo pipefail
base=$(cd "$(dirname "$0")" && pwd)
source "$base/env.sh"
test "$(git branch --show-current)" = feat-sensor-validation
export DRIVE_NAV_LOG="${DRIVE_NAV_LOG:-$REPAIR_SENSOR_RUN_DIR/nav2.log}"
python3 "$base/drive.py" --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
