#!/bin/bash
# 흡착 박스 시험 실행 래퍼 · 인자는 suction_box_carry_test.py 로 전달 · 출력: $OUT (기본 /tmp/suction_box_carry_run)
ISAAC=${ISAAC:-$HOME/Documents/Codex/2026-12-12/new-chat-2/isaacsim}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-/tmp/suction_box_carry_run}
mkdir -p "$OUT"
result="$OUT/result.json"
previous_result=$(stat -c '%i:%y:%z:%s' "$result" 2>/dev/null)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH "$ISAAC/python.sh" "$HERE/suction_box_carry_test.py" --out "$OUT" "$@" \
  > "$OUT/stdout.log" 2> "$OUT/stderr.log"
code=$?
# Kit can exit during shutdown before Python returns its result code.
if [[ "$code" == 0 ]]; then
  current_result=$(stat -c '%i:%y:%z:%s' "$result" 2>/dev/null)
  if [[ -z "$current_result" || "$current_result" == "$previous_result" ]]; then
    echo "Missing result for this run: $result" >&2
    code=1
  else
    python3 -c 'import json, sys; sys.exit(0 if json.load(open(sys.argv[1]))["ok"] is True else 1)' "$result"
    code=$?
  fi
fi
grep -E "^\[carry\]|Traceback|Error" "$OUT/stdout.log" "$OUT/stderr.log" | grep -v -i warning | tail -60
echo "exit=$code"
exit $code
