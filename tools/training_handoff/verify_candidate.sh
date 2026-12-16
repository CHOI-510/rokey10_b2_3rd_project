#!/usr/bin/env bash
# Run CPU checks against an existing build of this checkout.
set -eo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo"
source /opt/ros/jazzy/setup.bash
export REPAIR_BUILD_DIR="${REPAIR_BUILD_DIR:-$repo/.v2-build}"
source "$REPAIR_BUILD_DIR/install/local_setup.bash"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$(mktemp -d)}"
export REPAIR_CONFIG_DIR="$repo/repair_common/config"
git diff --check
if python3 -c 'from pxr import Usd' 2>/dev/null; then
    ./run.sh check --usd
else
    ./run.sh check
fi
python3 - <<'PY'
import compileall
import sys
from pathlib import Path
import yaml
from repair_interfaces.action import MoveTo, PickPlace
from repair_navigation_vision.nav_camera_detector import NavCameraDetector

trees = ('tools/training_handoff', 'tools/system_v2', 'repair_bringup', 'repair_common',
         'robotics', 'operations', 'isaacpjt/bridges', 'isaacpjt/repair_shop')
if not all(compileall.compile_dir(root, quiet=1) for root in trees):
    sys.exit(1)
paths = [*Path('repair_common/config').rglob('*.yaml'),
         *Path('robotics/repair_navigation/params').glob('*.yaml'),
         *Path('robotics/repair_navigation/maps').glob('*.yaml')]
for path in paths:
    list(yaml.safe_load_all(path.read_bytes()))
assert 'mode' in MoveTo.Goal.get_fields_and_field_types()
assert 'preset' in PickPlace.Goal.get_fields_and_field_types()
assert NavCameraDetector.classes.keys() == {0, 2}
print(f'PASS Python imports/compile and {len(paths)} YAML files')
PY
rosdep check --from-paths repair_bringup repair_common repair_interfaces robotics operations facility applications --ignore-src   || echo 'DEPENDENCY CHECK INCOMPLETE: see rosdep output'
python3 -m pytest -q robotics/repair_navigation/test repair_bringup/test     isaacpjt/repair_shop/test/test_worker_tray_layout.py
python3 -m pytest -q operations/repair_control/test repair_common/test operations/repair_database/test     isaacpjt/repair_shop/suction/tests/test_grip_state.py robotics/repair_vision/test/test_model_catalog.py
python3 tools/training_handoff/verify_launch.py
