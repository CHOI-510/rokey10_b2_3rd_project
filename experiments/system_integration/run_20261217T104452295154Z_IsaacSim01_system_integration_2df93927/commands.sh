#!/usr/bin/env bash
env PYTHONPATH=operations/repair_database python3 -m pytest -q operations/repair_database/test/test_db.py -k simulation_reset
