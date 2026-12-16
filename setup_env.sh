#!/usr/bin/env bash
# 사용법:  source setup_env.sh a|b|c [local] [rmf]
#   a: PC A (Isaac GPU 노트북 · 주행 · 팔)   b: PC B (관제 · GUI)   c: PC C (비전)
#   local: whitelist 없이 (와이파이만 있을 때 등) · 평소엔 안 붙여도 fake 테스트 됨 (127.0.0.1 포함)
#   rmf: 선택 확장 repair_openrmf를 함께 빌드
# !! Isaac Sim(isaac_python) 터미널에서는 source 하지 말 것 (파이썬 3.11 / 3.12 충돌) !!

PC="${1:-}"
case "$PC" in a|b|c) ;; *) echo "사용법: source setup_env.sh a|b|c [local] [rmf]"; return 1 2>/dev/null || exit 1 ;; esac

MODE=""
BUILD_ARGS=(--symlink-install)
WITH_RMF=false
for OPTION in "${@:2}"; do
  case "$OPTION" in
    local) MODE=local ;;
    rmf) WITH_RMF=true ;;
    *) echo "사용법: source setup_env.sh a|b|c [local] [rmf]"; return 1 2>/dev/null || exit 1 ;;
  esac
done
if [ "$WITH_RMF" = false ]; then
  BUILD_ARGS+=(--packages-ignore repair_openrmf)
fi

# 이 파일 위치: <ws>/src/repair_project/setup_env.sh  →  워크스페이스 = 두 단계 위
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$REPO_DIR/../.." && pwd)"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=136
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ "$MODE" = "local" ]; then
  unset FASTRTPS_DEFAULT_PROFILES_FILE
else
  export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/fastdds_whitelist.xml"
fi

# 외부 레포 (repair.repos · 나중에 repair_rmf 등) → <ws>/src/ 에 repair_project 와 나란히 받음
if command -v vcs >/dev/null 2>&1 && grep -q "type:" "$REPO_DIR/repair.repos" 2>/dev/null; then
  vcs import "$WS_DIR/src" < "$REPO_DIR/repair.repos"
fi

cd "$WS_DIR" || return 1

colcon build "${BUILD_ARGS[@]}" || return 1
source install/setup.bash

echo "[PC ${PC}] ROS_DOMAIN_ID=$ROS_DOMAIN_ID  RMW=$RMW_IMPLEMENTATION  DDS profile=${FASTRTPS_DEFAULT_PROFILES_FILE:-없음}"
case "$PC" in
  a) echo "  → ros2 launch repair_bringup pc_a.launch.py" ;;
  b) echo "  → ros2 launch repair_bringup pc_b.launch.py" ;;
  c) echo "  → ros2 launch repair_bringup pc_c.launch.py" ;;
esac
echo "  또는 한 번에: ros2 launch repair_bringup up.launch.py layout:=two|three|... (repair_common/config/deploy.yaml)"
echo "  (혼자 테스트: ros2 launch repair_bringup fake_all.launch.py)"
