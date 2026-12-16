#!/usr/bin/env bash
# 진열대 품목 스캔 → 접근 → 집기 → 로봇 트레이 spare 홈 → 작업자 트레이 시험 실행 래퍼.
# 사용: ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim ./run.sh --out /tmp/retail_oil --item engine_oil [--gui]
set -euo pipefail
ISAAC="${ISAAC:-$HOME/isaacsim}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH \
  "$ISAAC/python.sh" "$HERE/retail_pick_test.py" "$@"
