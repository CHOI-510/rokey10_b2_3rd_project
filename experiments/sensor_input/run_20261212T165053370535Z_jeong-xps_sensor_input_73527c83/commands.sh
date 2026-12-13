#!/usr/bin/env bash
bash -c 'export PYTHONPATH=/tmp/repair-sensor-usd; python3 isaacpjt/repair_shop/tools/inspect_navigation_usd.py isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd > "$EXPERIMENT_RUN_DIR/usd_geometry.json" && cat "$EXPERIMENT_RUN_DIR/usd_geometry.json"'
