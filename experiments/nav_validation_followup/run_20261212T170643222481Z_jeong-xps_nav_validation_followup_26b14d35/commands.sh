#!/usr/bin/env bash
bash -ec 'git show 82c539be6a5cc6474b03190e0eb55ce7fa2281d7:repair_navigation/params/ekf_sensor.yaml > "$EXPERIMENT_RUN_DIR/ekf_sensor.yaml"; python3 tools/experiment/check_synthetic_ekf.py "$EXPERIMENT_RUN_DIR/ekf_sensor.yaml" --robots "$1"' _ 4
