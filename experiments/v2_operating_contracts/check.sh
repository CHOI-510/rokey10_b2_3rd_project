#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export PATH="$HOME/.nvm/versions/node/v24.13.0/bin:$PATH"
export PYTHONPATH="$PWD/repair_common:$PWD/operations/repair_control:$PWD/operations/repair_database:$PWD/applications/repair_gui:$PWD/robotics/repair_vision:$PWD/robotics/repair_navigation:$PYTHONPATH"
python3 - <<'PY'
import ast
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
import yaml
for name in subprocess.check_output(['git', 'diff', '--name-only', 'origin/refactor/system-v2'], text=True).splitlines():
    path = Path(name)
    if path.suffix == '.py':
        ast.parse(path.read_bytes(), filename=name)
    elif path.suffix == '.yaml':
        yaml.safe_load(path.read_bytes())
    elif path.suffix == '.xml':
        ET.parse(path)
print('Changed Python, YAML, XML syntax passed')
PY
bash -n run.sh
node --version
node --check applications/repair_web/web/app.js
git diff --check origin/refactor/system-v2
python3 --version
python3 -m pytest -q repair_common/test/test_{v2_runtime_contract,config,assets,ops_config}.py operations/repair_control/test/test_{cooperative_reservations,work_request_entry,equipment,ops}.py repair_bringup/test/test_spawn_bringup.py "$@"
