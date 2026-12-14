#!/usr/bin/env bash
set -euo pipefail
root=$1
evidence=$2
shift 2
nvidia-smi
if ps -eo comm=,args= | awk '$1 == "kit" || $1 ~ /^isaac-sim/ || ($1 ~ /^python/ && $0 ~ /[ /](run_sim|perception_grasp|grasp_standalone)\.py([[:space:]]|$)/) {found=1} END {exit !found}'; then
  echo 'Isaac/Kit 사용 중'
  exit 75
fi
if nvidia-smi --query-compute-apps=pid --format=csv,noheader | grep -qE '^[[:space:]]*[0-9]'; then
  echo 'GPU compute 사용 중'
  exit 75
fi
export ISAAC="${ISAAC:-/home/rokey/isaacsim}" ROS_DOMAIN_ID=138 PYTHONDONTWRITEBYTECODE=1 PG_GUI=0
export COBOT3_FRONT_ARM_USD="$evidence/front.usd"
test -r "$COBOT3_FRONT_ARM_USD"
case " $* " in
  *" --item socket_wrench "*) test -r "${COBOT3_SEG13_ASSET:?}/socket_wrench.usda" ;;
  *" --item drill "*) test -r "${COBOT3_SEG13_ASSET:?}/drill.usda" ;;
esac
export XDG_CACHE_HOME="$evidence/kit/cache" XDG_CONFIG_HOME="$evidence/kit/config" XDG_DATA_HOME="$evidence/kit/data"
cd "$root/isaacpjt/repair_shop/perception"
exec ./run_case.sh "$@" --portable-root "$evidence/kit" --disable isaacsim.ros2.bridge
