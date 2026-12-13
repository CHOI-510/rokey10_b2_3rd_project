#!/usr/bin/env bash
bash -c 'python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py repair_navigation/test repair_common/test/test_config.py isaacpjt/repair_shop/test && python3 -m py_compile isaacpjt/repair_shop/{run_sim,spawn}.py repair_bringup/launch/{robot,pc_a,pc_a_integration}.launch.py && git diff --check'
