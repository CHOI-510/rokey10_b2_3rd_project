#!/usr/bin/env bash
bash -c 'bash test.sh && python3 -m pytest -q repair_gui/test && node --test repair_web/test/*.test.js'
