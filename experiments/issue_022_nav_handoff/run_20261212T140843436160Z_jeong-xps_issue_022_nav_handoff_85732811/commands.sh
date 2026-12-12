#!/usr/bin/env bash
bash -c 'source /opt/ros/jazzy/setup.bash && PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test'
