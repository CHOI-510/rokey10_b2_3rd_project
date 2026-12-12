#!/usr/bin/env bash
bash -c 'python3 -m py_compile isaacpjt/repair_shop/physics_lidar.py isaacpjt/repair_shop/physics_lidar_noise.py isaacpjt/repair_shop/run_sim.py && PYTHONPATH=isaacpjt/repair_shop python3 -m pytest -q isaacpjt/repair_shop/test/test_physics_lidar_noise.py'
