#!/usr/bin/env bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH PYTHONDONTWRITEBYTECODE=1 'PYTEST_ADDOPTS=-o cache_dir=/home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/final-stub-cache --basetemp=/home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/final-stub-pytest' bash test.sh
