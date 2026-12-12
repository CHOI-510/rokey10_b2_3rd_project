#!/usr/bin/env bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_sensor_ekf.py --reset-service'
