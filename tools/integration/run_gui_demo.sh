#!/usr/bin/env bash
# GPU 노트북(IsaacSim01) 1대 단독으로 Isaac Sim GUI + 실제 Nav2(AMCL+PhysX 라이다) + 240Hz 매니퓰레이션/협동 범퍼 + 관제 + 관리자 GUI를 한 번에 켜는 실행 스크립트.
# 같은 LAN의 다른 PC가 필요 없으며, 기본 ROS_DOMAIN_ID=142 + 루프백(127.0.0.1)으로 팀원(136)과 충돌하지 않는다.
#
# 사용법:
#   ~/3rd_project_ws_jihwan_int/src/repair_project/tools/integration/run_gui_demo.sh
#   ROBOTS=robot1,robot2,robot3,robot4 ~/3rd_project_ws_jihwan_int/src/repair_project/tools/integration/run_gui_demo.sh
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS_DIR="$(cd "$REPO_DIR/../.." && pwd)"

ROBOTS="${ROBOTS:-robot1,robot2}"
NAV_MODE="${NAV_MODE:-nav2}"     # 기본값: 실제 Nav2 + AMCL + CollisionMonitor (범퍼 집결/복귀 포함)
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
echo "  통합 GUI 단독 테스트 (1대 PC · 실제 Nav2 · 240Hz 무진동 제어 · 도메인 $DOMAIN_ID 격리)"
echo "  로봇: $ROBOTS | 주행모드: $NAV_MODE | 웹: http://localhost:$WEB_PORT"
echo "  - 단팔 공구: 관리자 GUI에서 [전동드릴 / 스패너 / 소켓렌치] 요청 (책상 -> 베이스 트레이 -> 작업대)"
echo "  - 협동 범퍼: 관리자 GUI에서 [앞 범퍼 (2대 협동)] 요청 (Nav2 집결 -> 양팔 파지·운반 -> Nav2 복귀)"
echo "================================================================"

# 1. Isaac Sim GUI 실행 (ROS 환경 오염 방지 · --physics-lidar 로 Nav2 라이다 활성화)
rm -f /tmp/jihwan_gui_isaac.log
(
    cd "$REPO_DIR"
    env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH \
        ROS_DOMAIN_ID="$DOMAIN_ID" \
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST" \
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp" \
        FASTRTPS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE" \
        COBOT3_SEG13_ASSET="$COBOT3_SEG13_ASSET" \
        isaacpjt/repair_shop/run_isaac.sh --robots "$ROBOTS" --play-on-start --physics-lidar
) > /tmp/jihwan_gui_isaac.log 2>&1 &
PIDS+=($!)

echo "[1/3] Isaac Sim GUI 부팅 대기 중 (로그: /tmp/jihwan_gui_isaac.log)..."
for i in $(seq 1 120); do
    if grep -q "grasp_mode=" /tmp/jihwan_gui_isaac.log 2>/dev/null; then
        echo "      → Isaac Sim 준비 완료 (${i}초)"
        break
    fi
    sleep 1
done
sleep 2

source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/local_setup.bash"

# 2. 실제 Nav2 + 매니퓰레이터 브리지 + 협동 운반 브리지 + 비전 서버 실행
if [ "$NAV_MODE" = "nav2" ]; then
    ros2 launch repair_bringup pc_a.launch.py \
        robots:="$ROBOTS" \
        cooperative_transport:=true \
        > /tmp/jihwan_gui_pca.log 2>&1 &
    PIDS+=($!)

    WEIGHTS_CAND="${SEG13_WEIGHTS:-$HOME/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt}"
    if [ -f "$WEIGHTS_CAND" ] && python3 -c "import ultralytics" 2>/dev/null; then
        export SEG13_WEIGHTS="$WEIGHTS_CAND"
        VISION_FAKE="false"
    else
        if [ -f "$WEIGHTS_CAND" ]; then
            echo "[gui_demo] 참고: best.pt는 존재하지만 시스템 python3에 ultralytics가 미설치되어 fake_detect_server로 실행합니다."
        fi
        VISION_FAKE="true"
    fi
    ros2 launch repair_bringup pc_c.launch.py use_fake:="$VISION_FAKE" \
        > /tmp/jihwan_gui_pcc.log 2>&1 &
    PIDS+=($!)

    echo "[2/3] Nav2(AMCL + MPPI + CollisionMonitor) + 협동 브리지 활성화 대기 중..."
    FIRST_ROBOT="${ROBOTS%%,*}"
    for i in $(seq 1 35); do
        ACT_LIST="$(ros2 action list 2>/dev/null || true)"
        if echo "$ACT_LIST" | grep -q "/${FIRST_ROBOT}/navigate_to_pose" && \
           echo "$ACT_LIST" | grep -q "/cooperative_transport"; then
            echo "      → Nav2 및 협동 액션 서버 준비 완료 (${i}초, vision_fake=$VISION_FAKE)"
            break
        fi
        sleep 1
    done
    sleep 3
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
    echo "[2/3] 직결 주행 + pick_place_server + cooperative_bridge_server 시작 완료"
    sleep 2
fi

# 3. 관제 + PyQt 관리자 GUI + 웹 대시보드
echo "[3/3] 관제 + 관리자 GUI 실행 (종료: Ctrl+C 또는 GUI 창 닫기)"
ros2 launch repair_bringup pc_b.launch.py \
    robots:="$ROBOTS" \
    cooperative_transport:=true \
    gui:=true \
    web:=true \
    web_port:="$WEB_PORT" \
    db_path:="$DB_PATH"
