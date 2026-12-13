#!/usr/bin/env bash
bash -c './test.sh && PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test/test_encounter_geometry.py && python3 tools/experiment/check_location_footprints.py'
