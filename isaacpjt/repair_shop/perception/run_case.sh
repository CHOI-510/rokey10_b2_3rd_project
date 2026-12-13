#!/usr/bin/env bash
# record_run.py 가 넘겨주는 EXPERIMENT_RUN_DIR 안에 결과를 남기는 래퍼 · 인자는 perception_grasp.py 로 그대로 전달
set -u
ISAAC=${ISAAC:-$HOME/Documents/Codex/2026-12-12/new-chat-2/isaacsim}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${EXPERIMENT_RUN_DIR:-/tmp/pgrasp_run}/artifacts
mkdir -p "$OUT"
# PG_GUI=1 이면 Isaac Sim 창을 띄워 보면서 실행 (Play 자동 · 끝난 뒤 PG_HOLD 초 창 유지) · 기본은 headless
if [ "${PG_GUI:-0}" = 1 ]; then MODE=(--autoplay --hold-open "${PG_HOLD:-20}"); else MODE=(--headless); fi
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO "$ISAAC/python.sh" "$HERE/perception_grasp.py" "${MODE[@]}" --out "$OUT" "$@" \
  > "$OUT/stdout.log" 2> "$OUT/stderr.log"
code=$?
grep -E "^\[pgrasp\]|^\[grasp\] (단계|배치|팔|손가락|그리퍼)|Traceback|Error" "$OUT/stdout.log" "$OUT/stderr.log" | grep -v Warning | tail -40
exit $code
