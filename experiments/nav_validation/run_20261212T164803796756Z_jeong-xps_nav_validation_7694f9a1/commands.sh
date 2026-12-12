#!/usr/bin/env bash
bash -ec './test.sh; PYTHONPATH="repair_navigation:isaacpjt/repair_shop:$PYTHONPATH" python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test; python3 tools/experiment/check_location_footprints.py; python3 -m py_compile tools/experiment/check_navigation_graph.py; git diff --check'
