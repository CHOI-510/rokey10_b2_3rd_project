# L3-B Fake 2대 (l3a kit/inside.sh 를 고친 것) · Docker 안이나 네이티브 ROS 에서 같은 스크립트
# REPO=협동3 저장소 · ADAPTER=repair_rmf 82793bb (feat-26-l3b-dispatch) 를 풀어 둔 폴더 · WORK=결과 폴더 · MODES="rmf_bid own"
set -eo pipefail
REPO=${REPO:-/repo} ADAPTER=${ADAPTER:-/work/adapter} WORK=${WORK:-/work}
source /opt/ros/jazzy/setup.bash
WS=${WS:-/tmp/ws_l3b}; mkdir -p $WS && cd $WS
rm -rf $WS/repo $WS/adapter; cp -r $REPO $WS/repo; cp -r $ADAPTER $WS/adapter; rm -rf $WS/repo/isaacpjt
[ -z "${SUCTION:-}" ] || sed -i "/^ *$SUCTION:/s/hardware: gripper/hardware: suction/" $WS/repo/repair_common/config/robots.yaml   # 혼합 하드웨어 시험
colcon build --base-paths $WS/repo $WS/adapter --packages-select repair_interfaces repair_common repair_database repair_control repair_navigation repair_bringup repair_web repair_gui repair_vision repair_manipulator repair_equipment repair_rmf > $WORK/build.log 2>&1
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-87} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for mode in ${MODES:-rmf_bid own}; do
  export ROS_LOG_DIR=$WORK/$mode-log; rm -rf $WORK/$mode.db* $WORK/$mode-graph
  setsid ros2 launch repair_bringup pc_a.launch.py use_fake:=true robots:=robot1,robot2 use_sim_time:=false > $WORK/$mode-pc_a.log 2>&1 & A=$!
  setsid ros2 launch repair_bringup pc_c.launch.py use_fake:=true > $WORK/$mode-pc_c.log 2>&1 & C=$!
  setsid ros2 launch repair_bringup rmf.launch.py profile:=fake allocator:=$mode gui:=false discovery_range:=LOCALHOST \
    db_path:=$WORK/$mode.db graph_dir:=$WORK/$mode-graph > $WORK/$mode-rmf-control.log 2>&1 & B=$!
  timeout 2400 python3 $(dirname $0)/${PROBE:-probe.py} $mode $WORK/$mode.db ${REPS:-10} 2>&1 | tee $WORK/$mode-probe.log || true
  { echo "REFUSED_not_owned=$(grep -c "REFUSED.*not_owned_by_control" $WORK/$mode-rmf-control.log)"; grep -h "L3-B\|RMF 입찰\|DISPATCH\|REFUSED" $WORK/$mode-rmf-control.log | head -80; } > $WORK/$mode-key.log || true
  kill -INT -- -$A -$B -$C 2>/dev/null || true; sleep 6; kill -KILL -- -$A -$B -$C 2>/dev/null || true
done
