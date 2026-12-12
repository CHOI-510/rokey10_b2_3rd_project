#!/usr/bin/env bash
bash -ec './test.sh; PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test; python3 tools/experiment/check_location_footprints.py; git diff --check'
