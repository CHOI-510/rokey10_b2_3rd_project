#!/usr/bin/env bash
# 공구상자 몸통 수직 파지 → 트레이 홈 넣기 시험 실행 래퍼.
# 사용: ISAAC=~/isaacsim ./run.sh --out /tmp/tb_A0 [--item toolbox_B] [--occupied toolbox_B] [--record 0.1]
set -euo pipefail
ISAAC="${ISAAC:-$HOME/isaacsim}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# ROS 환경이 섞이면 Isaac 번들 python 과 충돌하므로 제거
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH \
  "$ISAAC/python.sh" "$HERE/toolbox_body_grasp_test.py" "$@"
