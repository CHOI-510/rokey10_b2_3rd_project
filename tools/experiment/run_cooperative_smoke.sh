#!/usr/bin/env bash
# Run with the worktree's Jazzy overlay sourced.
set -eu
: "${EXPERIMENT_RUN_DIR:?Run through tools/experiment/record_run.py}"
export ROS_LOG_DIR="$EXPERIMENT_RUN_DIR/ros"
db="$EXPERIMENT_RUN_DIR/fake.db"
env --default-signal=INT ros2 launch repair_bringup fake_all.launch.py gui:=false db_path:="$db" \
    > "$EXPERIMENT_RUN_DIR/launch.log" 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" 2>/dev/null || true' EXIT
sleep 6
cli_status=0
ros2 run repair_control cli smoke --timeout 300 || cli_status=$?
echo "smoke_exit_code=$cli_status"
db_status=0
python3 - "$db" <<'PY' || db_status=$?
import sqlite3
import sys
from pathlib import Path

db = Path(sys.argv[1]).resolve()
with sqlite3.connect(db.as_uri() + '?mode=ro', uri=True) as con:
    row = con.execute("SELECT task_id, state FROM tasks WHERE task_id = 'T001'").fetchone()
print(' '.join(row) if row else 'T001 missing')
assert row == ('T001', 'SUCCESS')
PY
(( cli_status == 0 && db_status == 0 ))
