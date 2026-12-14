#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_common:${PYTHONPATH:-}" && python3 --version && python3 -m compileall -q isaacpjt/repair_shop && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py && bash test.sh'
