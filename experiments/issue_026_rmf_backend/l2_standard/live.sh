#!/usr/bin/env bash
set -eo pipefail
source "$HOME/3rd_project_ws/install/setup.bash"
export AMENT_PREFIX_PATH="/tmp/l2-resume-nav-fixed.6d1Ejq/overlay:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/tmp/l2-core-isaac.jxXBQc/rmf/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="/tmp/l2-core-isaac.jxXBQc/rmf/python:$PYTHONPATH"
export PYTHONPATH="$PWD/repair_navigation:$PYTHONPATH"
export ROS_DOMAIN_ID=169 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/rmf_agents/final/config/fastdds_loopback.xml"
export ROS_HOME="$EXPERIMENT_RUN_DIR/ros" ROS_LOG_DIR="$EXPERIMENT_RUN_DIR/ros/log"
export REPAIR_CONFIG_DIR="$PWD/repair_common/config"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
exec 9>>/tmp/repair-isaac-gpu.lock
flock -n 9
test -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)"
nvidia-smi > "$EXPERIMENT_RUN_DIR/gpu-start.txt"
bridge="$HOME/isaacsim-5.1.0/exts/isaacsim.ros2.bridge/jazzy/lib"
setsid timeout --signal=INT --kill-after=20 900 env -u CUDA_VISIBLE_DEVICES -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH ROS_DISTRO=jazzy LD_LIBRARY_PATH="$bridge" PYTHONUNBUFFERED=1 "$HOME/isaacsim-5.1.0/python.sh" isaacpjt/repair_shop/run_sim.py --headless --robots robot1,robot2 --physics-lidar --play-on-start --/app/renderer/resolution/width=320 --/app/renderer/resolution/height=240 > "$EXPERIMENT_RUN_DIR/isaac.log" 2>&1 9>&- &
sim_pid=$!
setsid env --default-signal=INT ros2 launch "$PWD/repair_bringup/launch/pc_a.launch.py" robots:=robot1,robot2 use_sim_time:=true l2_live_execution:=false > "$EXPERIMENT_RUN_DIR/nav.log" 2>&1 9>&- &
nav_pid=$!
trap 'kill -TERM -- "-$nav_pid" 2>/dev/null || true; kill -INT -- "-$sim_pid" 2>/dev/null || true; wait "$nav_pid" "$sim_pid" || true' EXIT
name="l2-core-$(basename "$EXPERIMENT_RUN_DIR" | tail -c 10)"
cleanup() {
    docker exec "$name" bash -lc 'source /opt/ros/jazzy/setup.bash; timeout 4 ros2 service call /control/estop std_srvs/srv/SetBool "{data: true}"' >> "$EXPERIMENT_RUN_DIR/stop.log" 2>&1 || true
    docker stop --time 8 "$name" >> "$EXPERIMENT_RUN_DIR/stop.log" 2>&1 || true
    kill -TERM -- "-$nav_pid" 2>/dev/null || true
    kill -INT -- "-$sim_pid" 2>/dev/null || true
    wait "$nav_pid" "$sim_pid" || true
}
trap cleanup EXIT
docker run --rm --pull never --name "$name" --network host --ipc host --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e RMW_IMPLEMENTATION \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/dds.xml -v "$FASTRTPS_DEFAULT_PROFILES_FILE:/dds.xml:ro" \
    -v "$PWD:/coop:ro" -v "$1/install:/out/install:ro" -v "$1/types:/types:ro" \
    -v "$2/graph:/graph:ro" -v "$EXPERIMENT_RUN_DIR:/evidence" --entrypoint bash repair-rmf:jazzy \
    -eo pipefail -c '
source /opt/ros/jazzy/setup.bash
source /out/install/local_setup.bash
export REPAIR_CONFIG_DIR=/coop/repair_common/config
export PYTHONPATH="/coop/repair_control:/coop/repair_database:/types/python:$PYTHONPATH"
export LD_LIBRARY_PATH="/types/lib:$LD_LIBRARY_PATH"
ros2 run rmf_traffic_ros2 rmf_traffic_schedule --ros-args -p use_sim_time:=true > /evidence/schedule.log 2>&1 &
ros2 run repair_rmf task_state_relay --ros-args -p port:=18788 > /evidence/relay.log 2>&1 &
for attempt in $(seq 1 15); do grep -q "Beginning traffic schedule node" /evidence/schedule.log && break; sleep 1; done
sleep 8
ros2 run repair_rmf adapter --ros-args -p graph_file:=/graph/live.graph.yaml -p fleet_file:=/graph/fleet.yaml \
  -p server_uri:=ws://127.0.0.1:18788/_internal -p robots:=robot1,robot2 -p pose_source:=tf \
  -p use_sim_time:=true -p allow_concurrent_motion:=true -p goal_timeout_sec:=180.0 \
  -p ownership_db:=/evidence/control.db \
  > /evidence/adapter.log 2>&1 &
allowlist=$(python3 -c "import yaml; print(\",\".join(yaml.safe_load(open(\"/graph/manifest.json\"))[\"live_allowlist\"]))")
exec python3 -m repair_control.control_node --ros-args -p robots:=robot1,robot2 -p move_backend:=rmf \
  -p rmf_transit_mode:=standard -p rmf_pose_source:=tf -p rmf_allowed_waypoints:="$allowlist" \
  -p db_path:=/evidence/control.db
' > "$EXPERIMENT_RUN_DIR/control.log" 2>&1 9>&- &
runner=$!
for attempt in $(seq 1 90); do
    if grep -q 'REGISTERED robot1' "$EXPERIMENT_RUN_DIR/adapter.log" 2>/dev/null &&
       grep -q 'REGISTERED robot2' "$EXPERIMENT_RUN_DIR/adapter.log"; then break; fi
    kill -0 "$runner"
    sleep 1
done
grep 'REGISTERED robot[12]' "$EXPERIMENT_RUN_DIR/adapter.log"
timeout 730 python3 "$2/probe.py" "$EXPERIMENT_RUN_DIR"
