#!/usr/bin/env bash
bash -ec '
    root="$EXPERIMENT_RUN_DIR/candidate"
    mkdir -p "$root/repair_navigation"
    for file in __init__.py drive_gate.py move_to_server.py terminal_alignment.py; do
      git show "5555c6f4a4b4f61e006408acfe95606c448f68bb:repair_navigation/repair_navigation/$file" > "$root/repair_navigation/$file"
    done
    PYTHONPATH="$root:$PYTHONPATH" python3 tools/experiment/check_drive_gate_bench.py "$root/repair_navigation/drive_gate.py" "$1"
  ' _ mismatch
