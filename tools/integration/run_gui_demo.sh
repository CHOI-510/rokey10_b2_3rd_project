#!/usr/bin/env bash
# GPU 노트북(IsaacSim01) 1대 단독으로 Isaac Sim GUI + 로봇 브리지 + 관제 + 관리자 GUI(PyQt + 웹)를 한 번에 켜는 테스트 스크립트.
# 같은 LAN의 다른 PC가 필요 없으며, 기본 ROS_DOMAIN_ID=142 + 루프백(127.0.0.1)으로 팀원(136)과 충돌하지 않는다.
#
# 사용법:
#   ~/3rd_project_ws_jihwan_int/src/repair_project/tools/integration/run_gui_demo.sh
#   ROBOTS=robot1,robot2,robot3,robot4 ~/3rd_project_ws_jihwan_int/src/repair_project/tools/integration/run_gui_demo.sh
#   NAV_MODE=nav2 ~/3rd_project_ws_jihwan_int/src/repair_project/tools/integration/run_gui_demo.sh   # 전체 Nav2+AMCL 사용 시
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS_DIR="$(cd "$REPO_DIR/../.." && pwd)"

ROBOTS="${ROBOTS:-robot1,robot2}"
NAV_MODE="${NAV_MODE:-direct}"   # direct = 무드리프트 PhysX 직결(권장·즉시동작) | nav2 = 전체 Nav2+AMCL
DOMAIN_ID="${ROS_DOMAIN_ID:-142}"
WEB_PORT="${WEB_PORT:-8080}"
DB_PATH="${DB_PATH:-/tmp/jihwan_gui_demo.db}"

rm -f "$DB_PATH" "${DB_PATH}-wal" "${DB_PATH}-shm"

export ROS_DOMAIN_ID="$DOMAIN_ID"
export ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"
export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/tools/integration/fastdds_loopback_only.xml"
export COBOT3_SEG13_ASSET="${COBOT3_SEG13_ASSET:-$HOME/Downloads/asset}"

PIDS=()
cleanup() {
    echo ""
    echo "[gui_demo] 종료 정리 중..."
    for p in "${PIDS[@]}"; do
        kill -INT "$p" 2>/dev/null || true
    done
    sleep 1
    for p in "${PIDS[@]}"; do
        kill -KILL "$p" 2>/dev/null || true
    done
}
trap cleanup EXIT INT TERM

echo "================================================================"
echo "  통합 GUI 단독 테스트 (1대 PC · LAN 불필요 · 도메인 $DOMAIN_ID 격리)"
echo "  로봇: $ROBOTS | 주행모드: $NAV_MODE | 웹: http://localhost:$WEB_PORT"
echo "  - 공구 테스트: 관리자 GUI에서 [스패너/드라이버/소켓렌치] 선택 후 요청"
echo "  - 범퍼 테스트: 관리자 GUI에서 [앞 범퍼] 선택 후 요청 (robot1+robot2 협동)"
echo "================================================================"

ISAAC_EXTRA=()
if [ "$NAV_MODE" = "nav2" ]; then
    ISAAC_EXTRA+=(--physics-lidar)
fi

# 1. Isaac Sim GUI 실행 (ROS 환경 오염 방지)
rm -f /tmp/jihwan_gui_isaac.log
(
    cd "$REPO_DIR"
    env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH \
        ROS_DOMAIN_ID="$DOMAIN_ID" \
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST" \
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp" \
        FASTRTPS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE" \
        COBOT3_SEG13_ASSET="$COBOT3_SEG13_ASSET" \
        isaacpjt/repair_shop/run_isaac.sh --robots "$ROBOTS" --play-on-start "${ISAAC_EXTRA[@]}"
) > /tmp/jihwan_gui_isaac.log 2>&1 &
PIDS+=($!)

echo "[1/4] Isaac Sim GUI 부팅 대기 중 (로그: /tmp/jihwan_gui_isaac.log)..."
for i in $(seq 1 90); do
    if grep -q "grasp_mode=" /tmp/jihwan_gui_isaac.log 2>/dev/null; then
        echo "      → Isaac Sim 준비 완료 (${i}초)"
        break
    fi
    sleep 1
done
sleep 2

source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/local_setup.bash"

# 2. 주행 + 팔 + 협동 브리지 실행
if [ "$NAV_MODE" = "nav2" ]; then
    ros2 launch repair_bringup pc_a.launch.py \
        robots:="$ROBOTS" \
        cooperative_bridge:=true \
        > /tmp/jihwan_gui_pca.log 2>&1 &
    PIDS+=($!)
    ros2 launch repair_bringup pc_c.launch.py use_fake:=true \
        > /tmp/jihwan_gui_pcc.log 2>&1 &
    PIDS+=($!)
    echo "[2/4] Nav2 + pc_a + pc_c 시작 (부팅 안정화 12초 대기...)"
    sleep 12
else
    python3 "$REPO_DIR/tools/integration/direct_nav_helper.py" --robots "$ROBOTS" \
        > /tmp/jihwan_gui_nav.log 2>&1 &
    PIDS+=($!)
    IFS=',' read -ra R_ARR <<< "$ROBOTS"
    for rid in "${R_ARR[@]}"; do
        ros2 run repair_manipulator pick_place_server --ros-args -r "__ns:=/$rid" \
            > "/tmp/jihwan_gui_pp_${rid}.log" 2>&1 &
        PIDS+=($!)
    done
    ros2 run repair_manipulator cooperative_bridge_server --ros-args -p timeout:=600.0 \
        > /tmp/jihwan_gui_coop_bridge.log 2>&1 &
    PIDS+=($!)
    echo "[2/4] 무드리프트 PhysX 주행 + pick_place_server + cooperative_bridge_server 시작 완료"
    sleep 2
fi

# 3. 관제 + PyQt 관리자 GUI + 웹 대시보드 (cooperative_transport:=true)
echo "[3/4] 관제 + 관리자 GUI 실행 (종료: Ctrl+C 또는 GUI 창 닫기)"
ros2 launch repair_bringup pc_b.launch.py \
    robots:="$ROBOTS" \
    cooperative_transport:=true \
    gui:=true \
    web:=true \
    web_port:="$WEB_PORT" \
    db_path:="$DB_PATH"
