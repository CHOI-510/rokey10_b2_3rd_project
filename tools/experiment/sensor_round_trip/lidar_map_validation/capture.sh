#!/bin/bash
set -eo pipefail
# The caller sources ROS Jazzy and the current checkout's colcon install.
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$repo"
output=${1:?Usage: capture.sh EXISTING_OUTPUT_DIRECTORY [legacy|unified] [route|return]}
scene=${2:-legacy}
mode=${3:-}
case "$mode" in ""|route|return) ;; *) exit 2 ;; esac
case "$scene" in legacy|unified) ;; *) exit 2 ;; esac
ros2 pkg prefix repair_bringup >/dev/null
export ROS_DOMAIN_ID=138 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY
run=$(mktemp -d "$(realpath "$output")/capture.XXXXXX")
echo "Capture: $run"
export ROS_LOG_DIR="$run/ros" ROS_HOME="$run/ros" ISAAC_LOG_PATH="$run/isaac.log"
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
date -Is > "$run/start"
printf 'scene=%s\nROS_DOMAIN_ID=%s\nROS_AUTOMATIC_DISCOVERY_RANGE=%s\nRMW_IMPLEMENTATION=%s\n'   "$scene" "$ROS_DOMAIN_ID" "$ROS_AUTOMATIC_DISCOVERY_RANGE" "$RMW_IMPLEMENTATION" > "$run/config.txt"
cp isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml "$run/"
cp robotics/repair_navigation/params/{ekf_lidar_icp,robot1_wheel_kinematics_lidar_icp}.yaml "$run/"
cp tools/experiment/sensor_round_trip/{nav2_sensor_limits.yaml,lidar_map_validation/precision_recovery.yaml} "$run/"
git rev-parse HEAD > "$run/git"
git status --short >> "$run/git"
git diff --binary > "$run/integration.patch"
ros2 topic list --no-daemon --spin-time 3 > "$run/preexisting_topics"
if rg -q '^(/robot1(/|$)|/clock$)' "$run/preexisting_topics"; then
  echo "BLOCKED: robot1 or /clock already present in domain 138"
  exit 3
fi
cleanup() {
  status=$?
  if [[ -n "${bag:-}" ]]; then kill -TERM -- "-$bag" 2>/dev/null || true; fi
  for pid in "${nav:-}" "${sim:-}"; do
    if [[ -n "$pid" ]]; then kill -INT -- "-$pid" 2>/dev/null || true; fi
  done
  for _ in {1..10}; do
    pending=false
    for pid in "${bag:-}" "${nav:-}" "${sim:-}"; do
      if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then pending=true; fi
    done
    if [[ "$pending" == false ]]; then break; fi
    sleep .5
  done
  for pid in "${bag:-}" "${nav:-}" "${sim:-}"; do
    if [[ -n "$pid" ]]; then kill -TERM -- "-$pid" 2>/dev/null || true; fi
  done
  printf '%s\n' "$status" > "$run/exit_code"
  date -Is > "$run/end"
}
trap cleanup EXIT
cfg="$PWD/tools/experiment/sensor_round_trip/lidar_map_validation"
ready() {
  timeout "$1" ros2 topic echo "$2" "$3" --once > "$4" &
  local reader=$!
  while kill -0 "$reader" 2>/dev/null; do
    if ! kill -0 "$sim" 2>/dev/null; then
      kill -INT "$reader" 2>/dev/null || true
      return 4
    fi
    sleep 1
  done
  wait "$reader"
}
isaac_args=()
route_args=()
nav_env=()
if [[ "$mode" == return ]]; then
  cp -a repair_common/config "$run/return-config"
  python3 - "$run/return-config/robots.yaml" <<'PYTHON'
from pathlib import Path
import sys

import yaml

path = Path(sys.argv[1])
config = yaml.safe_load(path.read_text())
config["robots"]["robot1"]["home"] = "lift_1_wait"
path.write_text(yaml.safe_dump(config, sort_keys=False))
PYTHON
  isaac_dir=${ISAAC_DIR:-"$HOME/isaacsim"}
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
    "$isaac_dir/python.sh" "$cfg/return_scene.py" "$run"
  isaac_args+=(--scene-usd "$run/return_front_arm.usd")
  route_args+=(--return-only)
  nav_env+=(REPAIR_CONFIG_DIR="$run/return-config")
fi
setsid isaacpjt/repair_shop/run_isaac.sh --headless "${isaac_args[@]}" --environment "$scene" --robots robot1 --play-on-start --sensor-odom --physics-lidar --sensor-config "$PWD/isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml" --sim-telemetry-file "$run/telemetry.json" --/app/runLoops/main/rateLimitEnabled=true --/app/runLoops/main/rateLimitFrequency=60 > "$run/isaac-launch.log" 2>&1 &
sim=$!
ready 90 /robot1/drive_mode std_msgs/msg/String "$run/drive_mode"
grep -q sensor "$run/drive_mode"
setsid ros2 bag record -s sqlite3 -o "$run/bag" /clock /robot1/scan /robot1/map /robot1/collision_map /robot1/lidar/odom /robot1/odometry/filtered /robot1/amcl_pose /robot1/tf /robot1/tf_static /robot1/sim_gt_pose > "$run/bag.log" 2>&1 &
bag=$!
setsid env "${nav_env[@]}" ros2 launch "$repo/repair_bringup/launch/robot.launch.py" ns:=robot1 fake_manip:=true sensor_odom:=true lidar_icp:=true scan_refine:=true wheel_kinematics_file:="$PWD/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml" move_to_params_file:="$cfg/precision_recovery.yaml" nav2_params_file:="$PWD/tools/experiment/sensor_round_trip/nav2_sensor_limits.yaml" > "$run/nav2.log" 2>&1 &
nav=$!
ready 60 /robot1/amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped "$run/amcl_sample.yaml"
if [[ -n "$mode" ]]; then
  python3 "$cfg/route.py" "$run/route.json" "${route_args[@]}" > "$run/route.log" 2>&1
else
  sleep 10
fi
kill -TERM -- "-$bag"
wait "$bag"
bag=
ros2 bag info "$run/bag" | tee "$run/bag_info.txt"
