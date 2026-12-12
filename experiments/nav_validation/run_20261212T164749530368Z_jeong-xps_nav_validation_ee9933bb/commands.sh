#!/usr/bin/env bash
bash -c 'export REPAIR_SMOKE_DIR="$EXPERIMENT_RUN_DIR/logs"; ./test.sh --smoke & smoke=$!; sleep 24; python3 tools/experiment/check_navigation_graph.py --control robot1 robot2 robot3 robot4; graph=$?; wait "$smoke"; result=$?; (( graph == 0 && result == 0 ))'
