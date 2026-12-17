#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && source .v2-build/install/local_setup.bash && python3 -m pytest -q robotics/repair_vision/test/test_detect_service.py operations/repair_control/test/test_isaac_links.py isaacpjt/repair_shop/toolbox_grasp/test_scan_geometry.py'
