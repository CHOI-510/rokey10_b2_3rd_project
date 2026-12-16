#!/usr/bin/env bash
# 작업자 트레이 스캔 배치 시험 래퍼. 사용: ISAAC=~/isaacsim ./run.sh --out /tmp/tp1 --scenario beside [--gui] [--place]
set -euo pipefail
ISAAC="${ISAAC:-$HOME/isaacsim}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH \
  "$ISAAC/python.sh" "$HERE/tray_place_test.py" "$@"
