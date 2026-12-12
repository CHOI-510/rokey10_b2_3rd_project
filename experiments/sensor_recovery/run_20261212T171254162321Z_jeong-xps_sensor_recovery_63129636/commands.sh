#!/usr/bin/env bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_wheel_recovery.py'
