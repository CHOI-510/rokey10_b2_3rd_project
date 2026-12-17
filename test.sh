#!/usr/bin/env bash
# 사용법
#   ./test.sh            단위 테스트 (관제 로직 · SQLite · yaml 일관성) — ROS 빌드 전에도 된다
#   ./test.sh --smoke    + fake 전체를 GUI 없이 띄워 한 사이클이 끝까지 도는지
#                          (먼저 source setup_env.sh b local)
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "== 단위 테스트 =="
REPAIR_CONFIG_DIR="$REPO/repair_common/config" \
PYTHONPATH="$REPO/repair_common:$REPO/operations/repair_control:$REPO/operations/repair_database:$REPO/applications/repair_gui:${PYTHONPATH:-}" \
  python3 -m pytest -q "$REPO/repair_common/test" "$REPO/operations/repair_control/test" "$REPO/operations/repair_database/test" "$REPO/applications/repair_gui/test"

if [ "${1:-}" = "--smoke" ]; then
  echo "== smoke (fake_all, gui:=false) =="
  command -v ros2 >/dev/null || { echo "ros2 없음 → source setup_env.sh b local 먼저"; exit 1; }
  LOG=/tmp/repair_smoke_launch.log
  LAUNCH_ARGS=(gui:=false apply_demo_inventory:=true)
  if [ -n "${REPAIR_SMOKE_DIR:-}" ]; then
    mkdir -p -- "$REPAIR_SMOKE_DIR"
    LOG="$REPAIR_SMOKE_DIR/repair_smoke_launch.log"
    LAUNCH_ARGS+=("db_path:=$REPAIR_SMOKE_DIR/repair_fake.db")
  fi
  # Bash background jobs can inherit SIGINT ignored in non-interactive shells.
  env --default-signal=INT ros2 launch repair_bringup fake_all.launch.py "${LAUNCH_ARGS[@]}" > "$LOG" 2>&1 &
  LAUNCH_PID=$!
  trap 'kill -INT $LAUNCH_PID 2>/dev/null; wait $LAUNCH_PID 2>/dev/null; echo "launch 로그: $LOG"' EXIT
  sleep 6
  ros2 run repair_control cli smoke --timeout 300
fi
