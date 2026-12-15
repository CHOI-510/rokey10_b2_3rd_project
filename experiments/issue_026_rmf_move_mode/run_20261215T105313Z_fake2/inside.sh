set -eo pipefail
source /opt/ros/jazzy/setup.bash
WS=/tmp/ws; mkdir -p $WS && cd $WS; cp -r /repo $WS/repo; cp -r /work/adapter $WS/adapter; rm -rf $WS/repo/isaacpjt
colcon build --base-paths $WS/repo $WS/adapter --packages-select repair_interfaces repair_common repair_database repair_control repair_navigation repair_bringup repair_web repair_gui repair_vision repair_manipulator repair_equipment repair_rmf > /work/build.log 2>&1
source install/setup.bash
export ROS_DOMAIN_ID=152 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for m in true false; do
  export ROS_LOG_DIR=/work/$m-log; rm -rf /work/$m-*.db* /work/$m-graph
  setsid ros2 launch repair_bringup pc_a.launch.py use_fake:=true robots:=robot1,robot2 use_sim_time:=false > /work/$m-pc_a.log 2>&1 & A=$!
  setsid ros2 launch repair_bringup pc_c.launch.py use_fake:=true > /work/$m-pc_c.log 2>&1 & C=$!
  setsid ros2 launch repair_bringup rmf.launch.py profile:=fake gui:=false discovery_range:=LOCALHOST move_mode:=$m db_path:=/work/$m.db graph_dir:=/work/$m-graph > /work/$m-rmf.log 2>&1 & B=$!
  timeout 300 python3 /work/probe.py > /work/$m-probe.log 2>&1 || true
  grep -h "NAVIGATE" /work/$m-rmf.log > /work/$m-navigate.log || true
  grep -h "MoveTo goal mode" /work/$m-pc_a.log > /work/$m-fake-mode.log || true
  kill -INT -- -$A -$B -$C 2>/dev/null || true; sleep 5; kill -KILL -- -$A -$B -$C 2>/dev/null || true
done
