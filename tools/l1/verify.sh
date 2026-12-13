#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
install=$(realpath "$1")
out=$(realpath -m "$2")
mkdir "$out"
source "$install/setup.bash"
export ROS_DOMAIN_ID=174 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="$out/ros-fixture"
bash "$repo/tools/l1/run.sh" --run "$out/launch" --db "$out/control.db" --domain "$ROS_DOMAIN_ID" > "$out/supervisor.log" 2>&1 &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
for (( tick=0; tick<300; tick++ )); do
  test ! -e "$out/launch/ready" || break
  kill -0 "$pid" || { cat "$out/supervisor.log"; exit 1; }
  sleep .25
done
test -f "$out/launch/ready" || { cat "$out/supervisor.log"; exit 1; }
if bash "$repo/tools/l1/run.sh" --run "$out/duplicate" --db "$out/duplicate.db"     --domain "$ROS_DOMAIN_ID" > "$out/duplicate.log" 2>&1; then
  echo 'Duplicate supervisor unexpectedly started' >&2
  exit 1
fi
test ! -e "$out/duplicate"
grep -q 'L1 domain already owned' "$out/duplicate.log"
python3 -u "$repo/tools/l1/fake_all.py" "$out/launch"
bash "$repo/tools/l1/stop.sh" "$out/launch"
wait "$pid"
grep -q 'L1 shutdown stop_observed=True' "$out/supervisor.log"
