#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")/../.."

export ROS_DOMAIN_ID=138
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"

exec ./isaacpjt/repair_shop/run_isaac.sh \
  --robots robot1,robot2,robot3 \
  --physics-lidar \
  --sensor-odom \
  --sensor-config "$PWD/isaacpjt/repair_shop/config/operational_sensor_input.yaml" \
  --nav-camera-depth \
  --no-cctv \
  --no-worker-walk \
  --play-on-start
