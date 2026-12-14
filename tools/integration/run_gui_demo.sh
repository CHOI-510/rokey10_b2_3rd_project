#!/usr/bin/env bash
# GPU 노트북(IsaacSim01) 1대 단독으로 Isaac Sim GUI + 브리지 + 관제 + 관리자 GUI(PyQt + 웹)를 한 번에 켜는 테스트 스크립트.
# 같은 LAN의 다른 PC가 필요 없으며, 기본 ROS_DOMAIN_ID=142 + 루프백(127.0.0.1)으로 팀원(136)과 충돌하지 않는다.
#
# 사용법:
#   ./src/repair_project/tools/integration/run_gui_demo.sh              # 기본: robot1,robot2 (공구 + 2대 협동 범퍼 모두 가능)
#   ROBOTS=robot1,robot2,robot3,robot4 ./src/repair_project/tools/integration/run_gui_demo.sh
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS_DIR="$(cd "$REPO_DIR/../.." && pwd)"

ROBOTS="${ROBOTS:-robot1,robot2}"
DOMAIN_ID="${ROS_DOMAIN_ID:-142}"
WEB_PORT="${WEB_PORT:-8080}"
DB_PATH="${DB_PATH:-/tmp/jihwan_gui_demo.db}"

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
echo "  로봇: $ROBOTS | 웹 대시보드: http://localhost:$WEB_PORT"
echo "  - 공구 테스트: 관리자 GUI에서 [스패너/드라이버/소켓렌치] 선택 후 요청"
echo "  - 범퍼 테스트: 관리자 GUI에서 [앞 범퍼] 선택 후 요청 (robot1+robot2 협동)"
echo "================================================================"

# 1. Isaac Sim GUI 실행 (ROS 환경 오염 방지)
(
    cd "$REPO_DIR"
    env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH \
        ROS_DOMAIN_ID="$DOMAIN_ID" \
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST" \
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp" \
        FASTRTPS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE" \
        COBOT3_SEG13_ASSET="$COBOT3_SEG13_ASSET" \
        isaacpjt/repair_shop/run_isaac.sh --robots "$ROBOTS" --play-on-start
) > /tmp/jihwan_gui_isaac.log 2>&1 &
PIDS+=($!)
echo "[1/4] Isaac Sim GUI 시작 (로그: /tmp/jihwan_gui_isaac.log) · 로딩 대기 18초..."
sleep 18

source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/local_setup.bash"

# 2. PC A (로봇 주행/팔 브리지 + 2대 협동 브리지)
ros2 launch repair_bringup pc_a.launch.py \
    robots:="$ROBOTS" \
    cooperative_bridge:=true \
    > /tmp/jihwan_gui_pca.log 2>&1 &
PIDS+=($!)
echo "[2/4] pc_a.launch.py 시작 (로그: /tmp/jihwan_gui_pca.log)"

# 3. PC C (비전 서버 · 가중치 미설치 시 fake_detect 자동 대역)
ros2 launch repair_bringup pc_c.launch.py use_fake:=true \
    > /tmp/jihwan_gui_pcc.log 2>&1 &
PIDS+=($!)
echo "[3/4] pc_c.launch.py (use_fake:=true) 시작"
sleep 3

# 4. PC B (관제 + PyQt 관리자 GUI + 웹 대시보드 · cooperative_transport:=true)
echo "[4/4] 관제 + 관리자 GUI 실행 (종료: Ctrl+C 또는 GUI 창 닫기)"
ros2 launch repair_bringup pc_b.launch.py \
    robots:="$ROBOTS" \
    cooperative_transport:=true \
    gui:=true \
    web:=true \
    web_port:="$WEB_PORT" \
    db_path:="$DB_PATH"
