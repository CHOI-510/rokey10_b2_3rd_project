#!/usr/bin/env bash
set -eo pipefail
: "${EXPERIMENT_RUN_DIR:?Run with tools/experiment/record_run.py}"
source /opt/ros/jazzy/setup.bash
export REPAIR_BUILD_DIR="${REPAIR_BUILD_DIR:-$PWD/.v2-build}"
source "$REPAIR_BUILD_DIR/install/local_setup.bash"
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="$EXPERIMENT_RUN_DIR/logs/ros"
timeout --signal=INT --kill-after=15s 225s ./run.sh system --fake --robots 1 --domain "$ROS_DOMAIN_ID" \
  --db-path "$EXPERIMENT_RUN_DIR/fake.db" --apply-demo-inventory --no-gui --no-web \
  --toolbox-supply-only --toolbox-batch-cleanup > "$EXPERIMENT_RUN_DIR/logs/launch.txt" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
for attempt in {1..15}; do
    if timeout 3 ros2 param set /robot1/fake_move_to_server speed 3.0; then break; fi
    kill -0 "$pid"
    sleep 0.5
done
timeout 201s python3 tools/training_handoff/verify_fake_toolboxes.py
