#!/usr/bin/env bash
# 교육장 유선 LAN 연동 & GPU 단독 통합 테스트 실행 도우미
# 사용법:
#   [GPU 노트북 · 터미널 1] ./tools/integration/run_lan_test.sh gpu_isaac
#   [GPU 노트북 · 터미널 2] ./tools/integration/run_lan_test.sh gpu_bridges
#   [LG 그램/관제 · 터미널 1] ./tools/integration/run_lan_test.sh gram_vision
#   [LG 그램/관제 · 터미널 2] ./tools/integration/run_lan_test.sh gram_control
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
MODE="${1:-help}"

# 개인 통합 검증 기본 도메인 = 142 (팀 공용 136 과 분리하여 옆자리 로봇 간섭 방지)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-142}"
# 같은 유선 LAN 서브넷 내 멀티 노트북 DDS 자동 탐색 허용 (LOCALHOST 잠금 해제!)
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
unset ROS_LOCALHOST_ONLY || true

ROBOTS="${ROBOTS:-robot1,robot2}"

case "$MODE" in
  gpu_isaac)
    echo "[GPU 노트북] Isaac Sim 통일 환경 실행 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, ROBOTS=$ROBOTS)"
    exec "$REPO/isaacpjt/repair_shop/run_isaac.sh" --robots "$ROBOTS" --play-on-start --physics-lidar --sensor-odom --nav-camera-depth \
        --sensor-config "$REPO/isaacpjt/repair_shop/config/operational_sensor_input.yaml"
    ;;
  gpu_bridges)
    echo "[GPU 노트북] 로봇 Nav2 + 팔 브리지 + 협동 운반 브리지 실행 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
    source /opt/ros/jazzy/setup.bash
    source "$REPO/../../install/local_setup.bash" 2>/dev/null || source "$REPO/install/local_setup.bash"
    exec ros2 launch repair_bringup pc_a.launch.py \
      robots:="$ROBOTS" \
      cooperative_transport:=true
    ;;
  gram_vision)
    echo "[LG 그램 / 비전] DetectServer(seg13 CPU 추론) 실행 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
    source /opt/ros/jazzy/setup.bash
    source "$REPO/../../install/local_setup.bash" 2>/dev/null || source "$REPO/install/local_setup.bash"
    exec ros2 launch repair_bringup pc_c.launch.py use_fake:=false
    ;;
  gram_control)
    echo "[LG 그램 / 관제] ControlNode + 협동 FSM 실행 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, ROBOTS=$ROBOTS)"
    source /opt/ros/jazzy/setup.bash
    source "$REPO/../../install/local_setup.bash" 2>/dev/null || source "$REPO/install/local_setup.bash"
    exec ros2 launch repair_bringup pc_b.launch.py \
      gui:=false \
      cooperative_transport:=true \
      robots:="$ROBOTS" \
      db_path:=/tmp/repair_lan_integration.db
    ;;
  *)
    cat <<'EOF'
사용법: ./tools/integration/run_lan_test.sh <모드>

  gpu_isaac    : [GPU 노트북] Isaac Sim 통일 환경 실행 (공구함 3종 + 범퍼 픽업/수령 거치대 2개 + 4대 공용 하드웨어)
  gpu_bridges  : [GPU 노트북] Nav2 + pick_place_server + cooperative_bridge_server 실행
  gram_vision  : [LG 그램]    PR #34 seg13 DetectServer 실행
  gram_control : [LG 그램]    관제(control_node, cooperative_transport:=true) 실행

환경변수:
  ROS_DOMAIN_ID=142  (기본 142 · 팀 전체 합동 시 136)
  ROBOTS=robot1,robot2
EOF
    ;;
esac
