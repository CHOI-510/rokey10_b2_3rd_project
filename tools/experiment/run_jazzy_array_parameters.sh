#!/usr/bin/env bash
set -eu
: "${EXPERIMENT_RUN_DIR:?Use record_run.py}"
fixture="$EXPERIMENT_RUN_DIR/array_probe.yaml"
cat > "$fixture" <<'YAML'
/**:
  ros__parameters:
    wheel_names: [fl, fr, rl, rr]
    wheel_rate_matrix: [10.0, -10.0, -5.0, 10.0, 10.0, 5.0, 10.0, 10.0, -5.0, 10.0, -10.0, 5.0]
YAML
probe=tools/experiment/check_jazzy_array_parameters.py
case "${1:-minimal}" in
  minimal)
    for case_name in legacy typed; do
      python3 "$probe" "$case_name" --ros-args --params-file "$fixture"
    done
    python3 "$probe" missing
    # Exercise a real launch_ros Node with dictionary overrides.
    python3 - "$fixture" <<'PYLAUNCH'
import sys
from launch import LaunchDescription, LaunchService
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import yaml

with open(sys.argv[1], encoding='utf-8') as stream:
    overrides = yaml.safe_load(stream)['/**']['ros__parameters']
action = Node(executable=sys.executable,
              arguments=['tools/experiment/check_jazzy_array_parameters.py', 'typed'],
              parameters=[overrides], output='screen')
codes = []

def on_exit(event, _context):
    codes.append(event.returncode)
    return []

service = LaunchService()
service.include_launch_description(LaunchDescription([
    RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit)), action,
]))
assert service.run() == 0 and codes == [0], codes
PYLAUNCH
    ;;
  wheel|candidate)
    if [[ "$1" == candidate ]]; then
      sha=${2:?Provide a committed sensor SHA}
      root="$EXPERIMENT_RUN_DIR/committed_source"
      pkg="$root/repair_navigation"
      mkdir -p "$pkg"
      for file in __init__.py wheel_kinematics.py wheel_odometry.py; do
        git show "$sha:repair_navigation/repair_navigation/$file" > "$pkg/$file"
      done
      printf '%s
' "$sha" > "$root/commit.txt"
      export PYTHONPATH="$root:${PYTHONPATH:-}"
    fi
    python3 "$probe" wheel --ros-args --params-file "$fixture"
    if [[ "$1" == candidate ]]; then
      python3 tools/experiment/check_synthetic_wheel_odom.py
      python3 tools/experiment/check_synthetic_wheel_odom.py --clock-reset
    fi
    ;;
  *) exit 2 ;;
esac
