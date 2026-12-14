set -eo pipefail
source /opt/ros/jazzy/setup.bash
mkdir -p /tmp/ws && cd /tmp/ws
cp -r /repo /tmp/ws/repo; cp -r /work/adapter /tmp/ws/adapter; rm -rf /tmp/ws/repo/isaacpjt
colcon build --base-paths /tmp/ws/repo /tmp/ws/adapter --packages-select repair_interfaces repair_common repair_database repair_control repair_navigation repair_bringup repair_web repair_gui repair_vision repair_manipulator repair_equipment repair_rmf > /work/build.log 2>&1
source install/setup.bash
export ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
for backend in ${BACKENDS:-rmf reservations}; do
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR=/work/$backend-log
  rm -f /work/$backend.db*
  setsid ros2 launch repair_bringup pc_a.launch.py use_fake:=true robots:=robot1,robot2 use_sim_time:=false > /work/$backend-pc_a.log 2>&1 & A=$!
  setsid ros2 launch repair_bringup pc_c.launch.py use_fake:=true > /work/$backend-pc_c.log 2>&1 & C=$!
  if [ $backend = rmf ]; then
    setsid ros2 launch repair_bringup rmf.launch.py profile:=fake gui:=false discovery_range:=LOCALHOST db_path:=/work/rmf.db graph_dir:=/work/graph > /work/rmf-control.log 2>&1 & B=$!
  else
    setsid ros2 launch repair_bringup pc_b.launch.py gui:=false robots:=robot1,robot2 db_path:=/work/reservations.db > /work/reservations-control.log 2>&1 & B=$!
  fi
  timeout 600 python3 /work/probe.py $backend /work/$backend.db 2>&1 | tee /work/$backend-probe.log || true
  kill -INT -- -$A -$B -$C 2>/dev/null || true; sleep 6; kill -KILL -- -$A -$B -$C 2>/dev/null || true
done
