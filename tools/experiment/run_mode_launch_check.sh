#!/usr/bin/env bash
# Real-navigation launch plumbing for GT (default) and sensor modes. No Isaac.
# Usage: run_mode_launch_check.sh gt|sensor|sensor_empty [wheel_yaml]
set -u
: "${EXPERIMENT_RUN_DIR:?Run through tools/experiment/record_run.py}"
mode=$1; yaml=${2:-}
logs="$EXPERIMENT_RUN_DIR/logs"; mkdir -p "$logs"
args=(ns:=robot1 use_sim_time:=true)
case "$mode" in
  gt) ;;
  sensor) args+=(sensor_odom:=true wheel_kinematics_file:="$yaml") ;;
  sensor_empty) args+=(sensor_odom:=true) ;;   # repo default wheel YAML is intentionally empty
esac
env --default-signal=INT ros2 launch repair_bringup robot.launch.py "${args[@]}" >"$logs/robot.log" 2>&1 &
pid=$!
sleep 25
ros2 node list --no-daemon --spin-time 4 2>/dev/null | sort >"$logs/nodes.txt"
ros2 service list --no-daemon --spin-time 6 2>/dev/null | grep -E "robot1/reset|robot1/set_pose" >"$logs/ekf_services.txt"
kill -INT $pid 2>/dev/null; wait $pid 2>/dev/null
grep -E "wheel_odometry|move_to_server|/robot1/ekf" "$logs/nodes.txt" >"$logs/key_nodes.txt"
grep -E "Drive blocked|requires|Error|error" "$logs/robot.log" | head -20 >"$logs/gate_and_errors.txt"
cat "$logs/key_nodes.txt" "$logs/ekf_services.txt" "$logs/gate_and_errors.txt"
case "$mode" in
  gt)           grep -q wheel_odometry "$logs/nodes.txt" && exit 1; grep -q move_to_server "$logs/nodes.txt" ;;
  sensor)       grep -q wheel_odometry "$logs/nodes.txt" && grep -q move_to_server "$logs/nodes.txt" && grep -q "robot1/reset" "$logs/ekf_services.txt" ;;
  sensor_empty) ! grep -q move_to_server "$logs/nodes.txt" && grep -q "four verified wheel_names" "$logs/robot.log" ;;
esac
