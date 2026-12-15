#!/bin/bash
set -eo pipefail
base=$(cd "$(dirname "$0")" && pwd)
source "$base/env.sh"
test "$(git branch --show-current)" = feat-sensor-validation
exec 9>"$REPAIR_SENSOR_RUN_DIR/round-trip.lock"
flock -n 9
test ! -e "$REPAIR_SENSOR_RUN_DIR/attempt-started"
date -u +%FT%TZ >"$REPAIR_SENSOR_RUN_DIR/attempt-started"

for leg in outbound return; do
    if [[ "$leg" == outbound ]]; then target=lift_1_wait; else target=charge_A; fi
    DRIVE_PHASE="$leg" DRIVE_TARGET="$target" bash "$base/record.sh" "gui_${leg}_approach" bash "$base/measure.sh" || true
    run=$(find "$REPAIR_SENSOR_RUN_DIR/results/gui_${leg}_approach" -mindepth 1 -maxdepth 1 -type d -name 'run_*' -print -quit)
    seed=$(python3 - "$run" <<'PY'
from pathlib import Path
import csv,json,sys
r=Path(sys.argv[1])
d=json.loads((r/'precision_summary.json').read_text())
legs=d['legs']
if not legs or (legs[-1]['status']!=4 and d['error']!='Stopped near goal; separate LiDAR realignment eligible'):
    raise SystemExit(d['error'] or 'Approach did not end in a confirmed stop near the target')
with (r/'raw_poses.csv').open() as f:
    rows=[x for x in csv.DictReader(f) if x['series']=='amcl_pose']
print(json.dumps([float(rows[-1][k]) for k in ('x_m','y_m','yaw_rad')]))
PY
)
    RELOCALIZATION_AMCL_SEED="$seed" DRIVE_PHASE="${leg}_precision" DRIVE_TARGET="$target" \
        bash "$base/record.sh" "gui_${leg}_precision" bash -c '
        set -eo pipefail
        base=$1
        mkdir "$EXPERIMENT_RUN_DIR/realign"
        EXPERIMENT_RUN_DIR="$EXPERIMENT_RUN_DIR/realign" bash "$base/realign_table_surface.sh"
        bash "$base/measure.sh"
    ' bash "$base"
done
