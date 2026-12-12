#!/usr/bin/env bash
# Record a bounded GPU trial window while movement is operated separately.
set -eu
: "${EXPERIMENT_RUN_DIR:?Run through tools/experiment/record_run.py}"
if (( $# < 2 )) || [[ ! "$1" =~ ^[1-9][0-9]*$ ]]; then
  echo "Usage: $0 WALL_SECONDS robot1 [robot2 ...] [-- extra_topic ...]" >&2
  exit 2
fi
duration=$1
shift
topics=(/clock /tf /tf_static /control/status)
robots=()
while (( $# )) && [[ "$1" != -- ]]; do
  case "$1" in
    robot[1-4]) robots+=("$1") ;;
    *) echo "Invalid robot ID: $1" >&2; exit 2 ;;
  esac
  for suffix in scan odom odometry/filtered imu wheel_states wheel/odom amcl_pose \
      tf tf_static cmd_vel cmd_vel_nav cmd_vel_smoothed cmd_vel_monitored drive_mode collision_monitor_state move_to/_action/status navigate_to_pose/_action/status navigate_to_pose/_action/feedback; do
    topics+=("/$1/$suffix")
  done
  shift
done
(( ${#robots[@]} > 0 )) || exit 2
if (( $# )); then
  shift
  topics+=("$@")
fi
set +e
timeout --signal=INT --kill-after=15s "${duration}s" \
  ros2 bag record -o "$EXPERIMENT_RUN_DIR/navigation_bag" --topics "${topics[@]}"
result=$?
set -e
if (( result == 124 )) && [[ -s "$EXPERIMENT_RUN_DIR/navigation_bag/metadata.yaml" ]]; then
  exit 0
fi
if (( result == 0 )) && [[ ! -s "$EXPERIMENT_RUN_DIR/navigation_bag/metadata.yaml" ]]; then
  exit 1
fi
exit "$result"
