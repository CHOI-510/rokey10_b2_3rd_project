#!/usr/bin/env bash
bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/rokey/3rd_project_ws/install/setup.bash && python3 -m py_compile isaacpjt/repair_shop/equipment_link.py isaacpjt/repair_shop/lift_setup.py && ./test.sh && git diff --check'
