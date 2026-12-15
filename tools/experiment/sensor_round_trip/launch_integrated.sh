#!/bin/bash
set -eo pipefail
base=$(cd "$(dirname "$0")" && pwd)
source "$base/env.sh"
test "$(git branch --show-current)" = feat-sensor-validation
mkdir "$REPAIR_SENSOR_RUN_DIR"
export ROS_LOG_DIR="$REPAIR_SENSOR_RUN_DIR/ros"
export ISAAC_LOG_PATH="$REPAIR_SENSOR_RUN_DIR/isaac.log"
nohup setsid isaacpjt/repair_shop/run_isaac.sh --environment unified --robots robot1 --physics-lidar --play-on-start --sensor-odom --sensor-config "$PWD/isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml" --/app/runLoops/main/rateLimitEnabled=true --/app/runLoops/main/rateLimitFrequency=60 --exec "$base/route_view.py" >"$REPAIR_SENSOR_RUN_DIR/isaac-launch.log" 2>&1 </dev/null &
sim_pid=$!
echo "$sim_pid" > "$REPAIR_SENSOR_RUN_DIR/isaac.pid"
timeout 100 ros2 topic echo /robot1/drive_mode std_msgs/msg/String --once | grep 'sensor:'
nohup setsid ros2 launch repair_bringup robot.launch.py ns:=robot1 use_sim_time:=true sensor_odom:=true scan_refine:=true nav2_params_file:="$base/nav2_sensor_limits.yaml" move_to_params_file:="$base/precision_sensor.yaml" wheel_kinematics_file:="$PWD/repair_navigation/params/robot1_wheel_kinematics_lateral_validation.yaml" >"$REPAIR_SENSOR_RUN_DIR/nav2.log" 2>&1 </dev/null &
nav_pid=$!
echo "$nav_pid" > "$REPAIR_SENSOR_RUN_DIR/nav2.pid"
for attempt in {1..45}; do
    grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$REPAIR_SENSOR_RUN_DIR/nav2.log" && break
    kill -0 "$nav_pid"
    sleep 1
done
grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$REPAIR_SENSOR_RUN_DIR/nav2.log"
for key in scan_refine drive_gate sensor_odom; do
    timeout 8 ros2 param get /robot1/move_to_server "$key" | grep '^Boolean value is: True$'
done
timeout 8 ros2 param get /robot1/wheel_odometry wheel_rate_matrix | grep -- '-18.331'
for node in amcl collision_monitor; do
    timeout 8 ros2 lifecycle get "/robot1/$node" | grep '^active \[3\]$'
done
for param in max_velocity min_velocity; do
    timeout 8 ros2 param get /robot1/velocity_smoother "$param"
done
