#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /tmp/repair-spawn-action-install/local_setup.bash && export PYTHONPATH="$PWD/repair_common:$PWD/repair_navigation:$PYTHONPATH" && python3 repair_navigation/test/runtime/move_to_sensor_fault.py delay && python3 repair_navigation/test/runtime/move_to_sensor_fault.py reject'
