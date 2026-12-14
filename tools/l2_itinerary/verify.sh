#!/usr/bin/env bash
set -eo pipefail
if [[ $# -lt 2 || $# -gt 4 ]]; then
  echo "usage: $0 OUT ADAPTER_WORKTREE [SCENARIO|backend] [ROS_DOMAIN_ID]" >&2
  exit 2
fi
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
out=$(realpath -m -- "$1")
adapter=$(realpath -- "$2")
scenario=${3:-bidirectional}
domain=${4:-187}
mkdir -- "$out"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="$domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_HOME="$out/ros"
export ROS_LOG_DIR="$ROS_HOME/log" CUDA_VISIBLE_DEVICES="" PYTHONDONTWRITEBYTECODE=1
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
for repo in "$root" "$adapter"; do
  git -C "$repo" status --short --branch
  git -C "$repo" rev-parse HEAD
done > "$out/revisions.txt"
(
  cd "$out"
  colcon --log-base "$out/build-logs" build --base-paths "$root" "$adapter" --build-base "$out/build" \
    --install-base "$out/install" --packages-up-to repair_navigation repair_rmf
) > "$out/build.log" 2>&1
source "$out/install/local_setup.bash"
export PYTHONPATH="$root/repair_database:$adapter:$adapter/tools/l2:${PYTHONPATH:-}"
export L2_FOLLOW_FIXTURE="$root/tools/l2_itinerary/fake_follow_path.py"
if [[ "$scenario" == backend ]]; then
  python3 -u "$L2_FOLLOW_FIXTURE" | tee "$out/backend.log"
  python3 -u "$L2_FOLLOW_FIXTURE" --legacy | tee "$out/default.log"
else
  python3 -u "$adapter/tools/l2/verify.py" --evidence "$out/live" --scenario "$scenario" \
    --sim-tf --command-v1 --v8-ledger | tee "$out/console.log"
fi
