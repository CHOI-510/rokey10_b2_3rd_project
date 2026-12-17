#!/usr/bin/env bash
env PYTHONPATH=operations/repair_database:repair_common python3 -m pytest -q operations/repair_database/test/test_db.py operations/repair_database/test/test_reset_command.py
