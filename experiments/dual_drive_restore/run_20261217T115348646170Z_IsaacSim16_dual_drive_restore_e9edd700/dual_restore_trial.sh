#!/usr/bin/env bash
source "$HOME/repair_nav_debug_env.sh"
source "$REPAIR_BUILD_DIR/install/local_setup.bash"
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_LOG_DIR=/tmp/dual_restore_ros ISAAC_LOG_PATH="$EXPERIMENT_RUN_DIR/isaac.log"
./isaacpjt/repair_shop/run_isaac.sh --robots robot1,robot2 --physics-lidar --sensor-odom --sensor-config "$PWD/isaacpjt/repair_shop/config/multi_robot_sensor_input.yaml" --nav-camera-depth --no-worker-walk --no-cctv --headless --play-on-start > "$EXPERIMENT_RUN_DIR/sim.log" 2>&1 &
sim=$!
nav1=0; nav2=0
cleanup() { for pid in "$nav1" "$nav2" "$sim"; do if [ "$pid" -gt 1 ]; then kill -TERM "$pid" 2>/dev/null || :; fi; done; wait "$nav1" "$nav2" "$sim" 2>/dev/null || :; }
trap cleanup EXIT INT TERM
for robot in robot1 robot2; do
 ros2 launch repair_bringup robot.launch.py ns:="$robot" nav:=true manip:=false manip_task:=false use_fake:=false use_sim_time:=true sensor_odom:=true lidar_icp:=true wheel_kinematics_file:="$PWD/robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml" scan_refine:=true terminal_recovery:=true sensor_freshness_sec:=0.35 encounter_yield:=false isolated_local_escape:=true isolated_escape_body_bounds:="[-0.46625378727912903,-0.3965823450766484,0.46625378727912903,0.39658234593505254]" forward_vision:=true vision_slowdown:=true nav_vision_weights:="$HOME/robot_models/navigation/yolo11n.pt" nav2_params_file:="$PWD/robotics/repair_navigation/params/nav2_validated_forward.yaml" move_to_params_file:="$PWD/robotics/repair_navigation/params/multi_robot/dual_move_to.yaml" > "$EXPERIMENT_RUN_DIR/${robot}_nav.log" 2>&1 &
 if [ "$robot" = robot1 ]; then nav1=$!; else nav2=$!; fi
done
python3 /tmp/dual_restore_probe.py
status=$?
for robot in robot1 robot2; do
 timeout 8 ros2 param dump "/$robot/controller_server" > "$EXPERIMENT_RUN_DIR/${robot}_controller_actual.yaml" 2>&1 || :
done
exit "$status"
