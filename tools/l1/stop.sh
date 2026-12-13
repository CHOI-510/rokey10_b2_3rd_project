#!/usr/bin/env bash
set -e
python3 - "$1" <<'PY'
import json
import os
from pathlib import Path
import signal
import sys

owner = json.loads((Path(sys.argv[1]) / 'owner.json').read_text())
proc = Path('/proc') / str(owner['pid'])
if (proc.stat().st_uid != os.getuid()
        or (proc / 'stat').read_text().rsplit(')', 1)[1].split()[19] != owner['start_ticks']
        or b'repair_bringup.l1_run' not in (proc / 'cmdline').read_bytes().split(b'\0')):
    raise SystemExit('L1 supervisor identity no longer matches')
os.kill(owner['pid'], signal.SIGTERM)
PY
