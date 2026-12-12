#!/usr/bin/env bash
# Run from the repository with the isolated Jazzy overlay already sourced.
set -eu
: "${EXPERIMENT_RUN_DIR:?Run through tools/experiment/record_run.py}"
export REPAIR_SMOKE_DIR="$EXPERIMENT_RUN_DIR/logs"

env --default-signal=INT ./test.sh --smoke &
smoke_pid=$!
cleanup() {
  kill -INT "$smoke_pid" 2>/dev/null || true
  wait "$smoke_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# test.sh runs CPU tests before launch. Wait for its per-run launch log.
for ((i = 0; i < 90; i++)); do
  if [[ -s "$REPAIR_SMOKE_DIR/repair_smoke_launch.log" ]]; then
    break
  fi
  kill -0 "$smoke_pid" 2>/dev/null || break
  sleep 1
done
graph_status=0
python3 tools/experiment/check_navigation_graph.py --control --seconds 15 \
  robot1 robot2 robot3 robot4 || graph_status=$?
smoke_status=0
wait "$smoke_pid" || smoke_status=$?
trap - EXIT
(( graph_status == 0 && smoke_status == 0 ))
