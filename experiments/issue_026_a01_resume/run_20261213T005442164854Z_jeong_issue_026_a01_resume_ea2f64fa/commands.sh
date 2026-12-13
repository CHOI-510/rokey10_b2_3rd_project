#!/usr/bin/env bash
timeout -k 25 370 bash -c '
bash tools/d10_compat/verify.sh "$1" &&
python3 tools/d10_compat/check_sqlite.py "$1"
' bash /home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/d10-v6
