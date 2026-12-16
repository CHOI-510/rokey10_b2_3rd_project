#!/usr/bin/env bash
# 작업자 트레이 스캔 배치 시험 묶음 (헤드리스 · 각 조건 1회). 사용: ISAAC=~/isaacsim ./run_matrix.sh OUT_ROOT
# 정차 위치를 옮긴 조건은 시뮬 로봇이 팔 반작용으로 1~2 cm 밀려 기존 로봇 트레이 드리프트 가드(1.5 cm)에 걸리므로 모든 조건에서 --skip-drift-guard 를 쓴다.
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:?OUT_ROOT 필요}"
mkdir -p "$OUT"
fail=0
run() {   # run NAME 인자...  (ONLY="boxes mixed" 로 일부만 실행)
  local name="$1"; shift
  if [ -n "${ONLY:-}" ] && [[ " $ONLY " != *" $name "* ]]; then return; fi
  "$HERE/run.sh" --out "$OUT/$name" --place --skip-drift-guard "$@" > "$OUT/$name.log" 2>&1
  local verdict
  verdict=$(python3 -c "import json,sys;print(json.load(open('$OUT/$name/result.json'))['verdict'])" 2>/dev/null || echo NO_RESULT)
  echo "MATRIX $name $verdict"
  [ "$verdict" = PASS ] || fail=1
}
for s in empty beside boxes retail mixed far; do run "$s" --scenario "$s"; done
# 일반화: 로봇 정차 위치/방향/트레이를 바꿔도 같은 코드로 동작하는가 (기본 놓을 곳을 공구상자가 막은 beside)
run beside_shift_y --scenario beside --base-pose 2.93 2.35 3.14159
run beside_yaw15   --scenario beside --base-pose 2.93 2.57 2.89
run beside_tray2   --scenario beside --base-pose 13.93 2.57 3.14159
exit $fail
