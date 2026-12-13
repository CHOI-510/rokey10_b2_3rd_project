#!/usr/bin/env bash
python3 -m pytest -p no:cacheprovider --basetemp=/tmp/rmf-a01.Y1QGUzrN/recovery-sourced-pytest -q tools/recovery_qa/test_recovery.py
