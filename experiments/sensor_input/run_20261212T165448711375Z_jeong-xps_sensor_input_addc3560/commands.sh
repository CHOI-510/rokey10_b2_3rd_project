#!/usr/bin/env bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test && python3 -m py_compile isaacpjt/repair_shop/sensor_input.py isaacpjt/repair_shop/tools/{inspect_navigation_usd,check_sensor_ekf}.py repair_navigation/repair_navigation/wheel_odometry.py && git diff --check'
