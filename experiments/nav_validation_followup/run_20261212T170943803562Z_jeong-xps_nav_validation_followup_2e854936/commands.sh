#!/usr/bin/env bash
bash -ec 'git show 5555c6f4a4b4f61e006408acfe95606c448f68bb:repair_navigation/repair_navigation/drive_gate.py > "$EXPERIMENT_RUN_DIR/drive_gate.py"; python3 tools/experiment/check_drive_gate_bench.py "$EXPERIMENT_RUN_DIR/drive_gate.py" "$1"' _ ground_truth
