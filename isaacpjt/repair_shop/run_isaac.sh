#!/bin/bash
# Isaac 실행 (PC A) · 시스템 ROS 흔적을 지우고 Isaac 내장 ROS2(jazzy) 로 run_sim.py 실행
#   isaacpjt/repair_shop/run_isaac.sh                       # 통합 · 도메인 136
#   ROS_DOMAIN_ID=138 isaacpjt/repair_shop/run_isaac.sh     # 단독 테스트 (ROS 터미널과 같은 번호)
#   ISAAC_DIR=/opt/isaacsim isaacpjt/repair_shop/run_isaac.sh   # Isaac 이 ~/isaacsim 이 아닐 때
#   ... run_isaac.sh --headless                             # 뒤 인자는 run_sim.py 로 전달
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ISAAC_DIR="${ISAAC_DIR:-$HOME/isaacsim}"
DOMAIN="${ROS_DOMAIN_ID:-136}"

# Advisory lock held by the launcher and its children until this run ends.
LOCK_FILE=/tmp/repair-isaac-gpu.lock
if [ ! -e "$LOCK_FILE" ]; then
    (umask 022 && set -o noclobber && : > "$LOCK_FILE") 2>/dev/null || :
fi
exec 9<"$LOCK_FILE" || { echo "[run_isaac] ERROR: 시작 잠금을 열 수 없습니다: $LOCK_FILE" >&2; exit 1; }
if ! command -v flock >/dev/null; then
    echo "[run_isaac] ERROR: flock을 찾을 수 없습니다" >&2
    exit 1
fi
if ! processes=$(ps -eo pid=,comm=,args=); then
    echo "[run_isaac] ERROR: Isaac/Kit 프로세스 목록을 확인할 수 없습니다" >&2
    exit 1
fi
existing=$(printf '%s\n' "$processes" | awk '
    $2 ~ /^kit(-app)?$/ ||
    ($2 ~ /^python([0-9.]+)?$/ && ($0 ~ /\/kit\/python\/bin\/python|\/isaacsim\/|[[:space:]]isaacsim([[:space:]]|$)|[[:space:]\/]run_sim\.py([[:space:]]|$)/)) ||
    ($2 ~ /^isaac-sim/ && $0 !~ /run_isaac\.sh/) { print }
')
if [ -n "$existing" ]; then
    printf '[run_isaac] ERROR: 실행 중인 Isaac/Kit PID 및 명령어\n%s\n' "$existing" >&2
    exit 1
fi
if ! flock -n 9; then
    echo "[run_isaac] ERROR: 다른 실행이 잠금을 보유하고 있습니다: $LOCK_FILE" >&2
    exit 1
fi
if gpu_memory=$(nvidia-smi --query-gpu=index,memory.total,memory.free --format=csv,noheader,nounits); then
    printf '%s\n' "$gpu_memory" | awk -F, '
        NF == 3 && $3 ~ /^[[:space:]]*[0-9]+[[:space:]]*$/ {
            printf "[run_isaac] GPU %d: 전체 %d MiB, 가용 %d MiB\n", $1, $2, $3
            if ($3 < 8192)
                print "[run_isaac] WARNING: 가용 8 GiB 미만 (이번 통합의 경험적 보호 기준)"
            found = 1
        }
        END { if (!found) print "[run_isaac] WARNING: GPU 메모리 결과를 해석할 수 없습니다" }
    '
else
    echo "[run_isaac] WARNING: nvidia-smi GPU 메모리 검사 실패" >&2
fi

unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
export LD_LIBRARY_PATH=$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v -E "/opt/ros|3rd_project_ws" | paste -sd:)
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=$DOMAIN
export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/fastdds_whitelist.xml"
BRIDGE_LIB="$ISAAC_DIR/exts/isaacsim.ros2.bridge/jazzy/lib"
[ -d "$BRIDGE_LIB" ] || { echo "!! Isaac 내장 jazzy lib 없음: $BRIDGE_LIB (ISAAC_DIR=$ISAAC_DIR 확인)"; exit 1; }
export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$BRIDGE_LIB"
echo "[run_isaac] DOMAIN=$ROS_DOMAIN_ID  ISAAC=$ISAAC_DIR  REPO=$REPO_DIR"
cd "$REPO_DIR"
# The vendor python.sh launches another process. Use a private process group so
# ROS launch shutdown reaches Isaac as well as this wrapper.
stop_isaac() {
    local signal="$1" attempts
    kill -s "$signal" -- "-$isaac_pid" 2>/dev/null || return
    for attempts in {1..20}; do
        kill -0 -- "-$isaac_pid" 2>/dev/null || return
        sleep 0.1
    done
    kill -TERM -- "-$isaac_pid" 2>/dev/null || return
    for attempts in {1..20}; do
        kill -0 -- "-$isaac_pid" 2>/dev/null || return
        sleep 0.1
    done
    kill -KILL -- "-$isaac_pid" 2>/dev/null || true
}
env --default-signal=INT,TERM setsid "$ISAAC_DIR/python.sh" isaacpjt/repair_shop/run_sim.py "$@" \
    > >(tee "${ISAAC_LOG_PATH:-/tmp/run_sim.log}") 2>&1 &
isaac_pid=$!
trap 'stop_isaac INT; wait "$isaac_pid" 2>/dev/null; exit 130' INT
trap 'stop_isaac TERM; wait "$isaac_pid" 2>/dev/null; exit 143' TERM
wait "$isaac_pid"
