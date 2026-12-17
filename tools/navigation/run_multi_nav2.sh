#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$(realpath "$0")")/../.."

PIDS=()

cleanup() {
    trap - EXIT INT TERM
    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    wait || true
}

trap cleanup EXIT INT TERM

for robot in robot1 robot2 robot3; do
    echo "[START] $robot Nav2"

    "./tools/navigation/run_${robot}_nav2.sh" \
        > "/tmp/${robot}_nav2.log" 2>&1 &

    PIDS+=("$!")
    sleep 3
done

echo "===== Nav2 processes started ====="
echo "robot1: /tmp/robot1_nav2.log"
echo "robot2: /tmp/robot2_nav2.log"
echo "robot3: /tmp/robot3_nav2.log"

wait -n "${PIDS[@]}"
