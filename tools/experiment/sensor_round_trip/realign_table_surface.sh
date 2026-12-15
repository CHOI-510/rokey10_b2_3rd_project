#!/bin/bash
set -eo pipefail
base=$(cd "$(dirname "$0")" && pwd)
source "$base/env.sh"
test "$(git branch --show-current)" = feat-sensor-validation
python3 "$(dirname "$0")/realign_table_surface.py" --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
