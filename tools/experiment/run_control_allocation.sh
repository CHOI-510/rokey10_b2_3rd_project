#!/usr/bin/env bash
set -eu
: "${EXPERIMENT_RUN_DIR:?Use record_run.py}"
mode=${1:?Specify partial or full}
export QT_QPA_PLATFORM=offscreen
run_dir=$(realpath "$EXPERIMENT_RUN_DIR")
export EXPERIMENT_RUN_DIR="$run_dir"
cp -r repair_common/config "$run_dir/test_config"
export REPAIR_CONFIG_DIR="$run_dir/test_config"
case "$mode" in
  partial) robots=robot1,robot2 ;;
  web)
    robots=robot1,robot4
    sed -i '/^  charge_rate:/s/0.10/0.0/' "$REPAIR_CONFIG_DIR/robots.yaml"
    ;;
  full)
    robots=robot1,robot2,robot3,robot4
    # Make robot4 eligible in this fixture while retaining its priority order.
    sed -i '/^  robot4:/s/battery: 35.0/battery: 60.0/' "$REPAIR_CONFIG_DIR/robots.yaml"
    ;;
  *) exit 2 ;;
esac
pids=()
cleanup() {
  if (( ${#pids[@]} )); then
    kill -INT "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() {
  local label=$1
  shift
  env --default-signal=INT "$@" > "$run_dir/logs/$label.log" 2>&1 &
  pids+=("$!")
}
start pc_a ros2 launch repair_bringup pc_a.launch.py use_fake:=true robots:="$robots"
start pc_b ros2 launch repair_bringup pc_b.launch.py gui:=false db_path:="$run_dir/control.sqlite"
start pc_c ros2 launch repair_bringup pc_c.launch.py use_fake:=true
if [[ "$mode" == partial ]]; then
  for robot in robot3 robot4; do
    arm="$(ros2 pkg prefix repair_manipulator)/lib/repair_manipulator/fake_pick_place_server"
    start "$robot-arm" "$arm" --ros-args -r __ns:="/$robot"
  done
fi
if [[ "$mode" == web ]]; then
  python3 tools/experiment/check_web_runtime.py
else
  python3 tools/experiment/check_control_allocation.py "$mode"
fi
