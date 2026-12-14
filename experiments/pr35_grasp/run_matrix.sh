#!/usr/bin/env bash
set -euo pipefail
repo=$(git rev-parse --show-toplevel)
cd "$repo"
scripts="$repo/experiments/pr35_grasp"
evidence=$(realpath "$1")
variant=$2
item=$3
shift 3
export ISAAC="${ISAAC:-/home/rokey/isaacsim}" ROS_DOMAIN_ID=138 PYTHONDONTWRITEBYTECODE=1
case "$variant" in
  A) source_tree="$evidence/main"; tested_sha=f5ebecaf ;;
  B|C) source_tree="$repo"; tested_sha=$(git rev-parse HEAD) ;;
  *) exit 2 ;;
esac
case "$item" in
  spanner|socket_wrench) yaw=-40 ;;
  drill) yaw=0 ;;
  *) exit 2 ;;
esac
if [[ "$variant" == C ]]; then
  args=(--tray-mount base --support flat --support-height 0.80 --arm-raise 0.25
        --start-home --home-pan 180 --obs-tilt 30 --obs-dist 0.42 --obs-joint --mimic-freq 25000
        --swing-speed 0.5 --empty-speed 1.5 --place-at tray --timeout 800
        --offset -0.03 0.04 --dyaw "$yaw")
  if [[ "$item" == spanner ]]; then
    args+=(--mimic-freq 2500)
  fi
else
  args=(--tray-mount base --support flat --offset -0.03 0.04 --dyaw "$yaw"
        --timeout 800 --place-at tray)
  if [[ "$item" == spanner ]]; then
    args+=(--plane-aware --grip-fixed-n 25)
  fi
fi
exec python3 tools/experiment/record_run.py run --output "$evidence" \
  --experiment "pr35_${variant}_${item}" --issue 35 --isaac-version "$(cat "$ISAAC/VERSION")" \
  --condition "$variant $item SHA=$tested_sha headless ROS_DOMAIN_ID=138" \
  --config "$scripts/gpu.sh" --config "$source_tree/isaacpjt/repair_shop/perception/grasp_profiles.yaml" \
  -- bash "$scripts/gpu.sh" "$source_tree" "$evidence" --item "$item" "${args[@]}" "$@"
