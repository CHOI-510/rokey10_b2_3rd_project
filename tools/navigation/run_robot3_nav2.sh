#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")/../.."

source /opt/ros/jazzy/setup.bash
source "$HOME/3rd_project_ws/install_v2/setup.bash"

export ROS_DOMAIN_ID=138
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"

BASE="$PWD/tools/experiment/local_escape/final_20261216"
PARAMS="$PWD/robotics/repair_navigation/params"

NAV_CONFIG="$PARAMS/nav2_validated_forward.yaml"
MOVE_CONFIG="$PARAMS/multi_robot/robot3_move_to.yaml"
WEIGHTS="$HOME/robot_models/navigation/yolo11n.pt"

for f in "$NAV_CONFIG" "$MOVE_CONFIG" "$WEIGHTS"; do
    test -f "$f" || {
        echo "필수 파일 누락: $f"
        exit 1
    }
done

exec ros2 launch repair_bringup robot.launch.py \
  ns:=robot3 \
  nav_composition:=False \
  nav:=true \
  manip:=false \
  manip_task:=false \
  use_fake:=false \
  use_sim_time:=true \
  sensor_odom:=true \
  lidar_icp:=true \
  wheel_kinematics_file:="$PARAMS/robot1_wheel_kinematics_lidar_icp.yaml" \
  scan_refine:=true \
  terminal_recovery:=true \
  sensor_freshness_sec:=0.35 \
  encounter_yield:=false \
  isolated_local_escape:=false \
  isolated_escape_body_bounds:="[-0.46625378727912903,-0.3965823450766484,0.7357871835947525,0.39658234593505254]" \
  forward_vision:=true \
  vision_slowdown:=true \
  nav_vision_weights:="$WEIGHTS" \
  nav2_params_file:="$NAV_CONFIG" \
  move_to_params_file:="$MOVE_CONFIG"
