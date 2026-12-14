#!/usr/bin/env bash
# record_run.py 가 넘겨주는 EXPERIMENT_RUN_DIR(또는 기본 /tmp/coop_bumper_run)에 결과를 남기는 실행 래퍼
# PG_GUI=1 지정 시 GUI 창을 열어 전 과정을 실시간 표시하고 완료 후 20초간 유지한다.
set -u
ISAAC=${ISAAC:-$HOME/Documents/Codex/2026-12-12/new-chat-2/isaacsim}
HERE=$(cd "$(dirname "$0")" && pwd) || exit 1
OUT=${EXPERIMENT_RUN_DIR:-/tmp/coop_bumper_run}/artifacts
mkdir -p "$OUT" || exit 1
exec 9>"$OUT/.run.lock" || exit 1
flock -n 9 || { echo "Output directory is in use: $OUT" >&2; exit 1; }
rm -f -- "$OUT/result.json" || exit 1
run_id=$(python3 -I -c 'import uuid; print(uuid.uuid4())') || exit 1

GUI_ARGS=(--headless)
if [ "${PG_GUI:-0}" = "1" ]; then
  GUI_ARGS=(--gui-hold-seconds "${PG_GUI_HOLD:-20}")
fi

COOP_RUN_ID="$run_id" COOP_RUN_OUT="$OUT" \
  timeout --signal=TERM --kill-after=15 360 env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO \
  "$ISAAC/python.sh" "$HERE/coop_bumper_demo.py" "${GUI_ARGS[@]}" "$@" --out "$OUT" \
  > "$OUT/stdout.log" 2> "$OUT/stderr.log" 9>&-
code=$?

# Preserve the launcher's nonzero status even if it failed before Python started.
python3 -I - "$OUT/result.json" "$run_id" "$code" 2>> "$OUT/stderr.log" <<'PYTHON'
import json
import sys
import tempfile
from pathlib import Path

path = Path(sys.argv[1])
run_id = sys.argv[2]
code = int(sys.argv[3])
try:
    result = json.loads(path.read_text(encoding='utf-8'))
except (OSError, ValueError):
    result = {}
if not isinstance(result, dict) or result.get('run_id') != run_id:
    result = {}

if code == 0 and result.get('verdict') == 'PASS':
    sys.exit(0)
if not result.get('reason') or result.get('verdict') != 'FAIL':
    result['reason'] = f'launcher_exit:{code}' if code else 'missing_current_pass'
result.update(run_id=run_id, verdict='FAIL', launcher_exit_code=code)
with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, encoding='utf-8', delete=False) as stream:
    temporary = Path(stream.name)
    try:
        json.dump(result, stream, indent=2, ensure_ascii=False)
        stream.close()
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
print(f"FAIL: {result['reason']}", file=sys.stderr)
sys.exit(1)
PYTHON
result_code=$?
grep -E "^\[coop |Traceback|Error|PASS|FAIL" "$OUT/stdout.log" "$OUT/stderr.log" | tail -n 55 || true
if [ "$code" -ne 0 ]; then
  exit "$code"
fi
exit "$result_code"
