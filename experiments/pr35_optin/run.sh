#!/usr/bin/env bash
set -euo pipefail
evidence=$(realpath "$1")
case "$2" in
  A|B) args=(--tray-mount base --support flat --offset -0.03 0.04 --dyaw -40
             --timeout 800 --place-at tray --plane-aware --grip-fixed-n 25) ;;
  C) args=(--spanner-080 --offset -0.03 0.04 --dyaw -40) ;;
  *) exit 2 ;;
esac
root=$(git rev-parse --show-toplevel)
cd "$root"
source_tree=$root
if [[ "$2" == A ]]; then source_tree=$evidence/main; fi
export ISAAC="${ISAAC:-/home/rokey/isaacsim}" ROS_DOMAIN_ID=138 PYTHONDONTWRITEBYTECODE=1
exec python3 tools/experiment/record_run.py run --output "$evidence" \
  --experiment "pr35_${2}_spanner" --issue 35 --isaac-version "$(cat "$ISAAC/VERSION")" \
  --condition "PR #35 $2, 격리 headless PhysX" \
  --config "$source_tree/isaacpjt/repair_shop/perception/grasp_profiles.yaml" \
  -- bash experiments/pr35_grasp/gpu.sh "$source_tree" "$evidence" --item spanner "${args[@]}"
