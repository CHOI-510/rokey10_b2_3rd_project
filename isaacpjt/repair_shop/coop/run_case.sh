#!/usr/bin/env bash
# record_run.py 가 넘겨주는 EXPERIMENT_RUN_DIR(또는 기본 /tmp/coop_bumper_run)에 결과를 남기는 실행 래퍼
# PG_GUI=1 지정 시 GUI 창을 열어 전 과정을 실시간 표시하고 완료 후 20초간 유지한다.
set -u
ISAAC=${ISAAC:-$HOME/Documents/Codex/2026-12-12/new-chat-2/isaacsim}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${EXPERIMENT_RUN_DIR:-/tmp/coop_bumper_run}/artifacts
mkdir -p "$OUT"

GUI_ARGS=(--headless)
if [ "${PG_GUI:-0}" = "1" ]; then
  GUI_ARGS=(--gui-hold-seconds "${PG_GUI_HOLD:-20}")
fi

timeout --signal=TERM --kill-after=15 360 env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO \
  "$ISAAC/python.sh" "$HERE/coop_bumper_demo.py" "${GUI_ARGS[@]}" --out "$OUT" "$@" \
  > "$OUT/stdout.log" 2> "$OUT/stderr.log"
code=$?
grep -E "^\[coop |Traceback|Error|PASS|FAIL" "$OUT/stdout.log" "$OUT/stderr.log" | tail -n 55 || true
exit $code
