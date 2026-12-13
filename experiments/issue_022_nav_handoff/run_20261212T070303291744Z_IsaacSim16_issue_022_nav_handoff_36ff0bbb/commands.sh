#!/usr/bin/env bash
bash -c './test.sh && PYTHONPATH="$PWD/repair_navigation" python3 -m pytest -q repair_navigation/test/test_encounter_geometry.py'
