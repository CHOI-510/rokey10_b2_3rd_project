#!/usr/bin/env bash
# Reuse an already running, dedicated robot1 Isaac/Nav2 stack.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
usage() {
  printf 'Usage: [L1_PROBE=destinations] bash tools/l1/gpu-final.sh ADAPTER_CLONE DOMAIN OUTPUT_PARENT\n'
}
if [[ ${1:-} == --help ]]; then
  usage
  exit 0
fi
if [[ $# != 3 || ! $2 =~ ^[1-9][0-9]{0,2}$ ]] || (( $2 > 232 )); then
  usage >&2
  exit 2
fi
adapter=$(realpath "$1")
domain=$2
probe_mode=${L1_PROBE:-cancel}
case "$probe_mode" in
  cancel|destinations) ;;
  *) usage >&2; exit 2 ;;
esac
image=${L1_RMF_IMAGE:-repair-rmf:jazzy}
ros_prefix=${L1_ROS_PREFIX:-/opt/ros/jazzy}
pin=3a42bcb1bfff41bf010a858bbf95ed783ca17262
git -C "$repo" diff --quiet HEAD -- || {
  printf 'Use the clean, committed L1 candidate.\n' >&2
  exit 1
}
mkdir -p "$3"
out=$(mktemp -d "$(realpath "$3")/live-final.XXXXXXXX")
name="$(basename "$out")"
printf '%s\n' "$out"
git -C "$repo" rev-parse HEAD > "$out/git-sha"
git -C "$repo" diff --binary HEAD > "$out/input.patch"
git -C "$repo" status --porcelain > "$out/git-status"
cp "$here/live-$probe_mode-probe.py" "$out/probe.py"
cfg="$out/fastdds_loopback.xml"
git -C "$adapter" show "$pin:config/fastdds_loopback.xml" > "$cfg"
{
  date -Ins
  hostname
  uname -srmo
  printf 'DDS domain=%s, adapter=%s, ROS prefix=%s\n' "$domain" "$pin" "$ros_prefix"
  docker image inspect "$image" --format '{{.Id}} {{.Architecture}}'
} > "$out/environment.txt"
mkdir -p "$out/nav-overlay/lib" "$out/nav-overlay/python"
cp -a "$ros_prefix"/lib/lib{nav2,geographic}_msgs*.so "$out/nav-overlay/lib/"
cp -a "$ros_prefix"/lib/python3.12/site-packages/{nav2_msgs,geographic_msgs} "$out/nav-overlay/python/"
docker run --rm --pull never --network none --ipc private --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -v "$repo:/coop:ro" -v "$adapter:/adapter:ro" -v "$out:/out" \
  --entrypoint bash "$image" /coop/tools/l1/build.sh /adapter /out/build > "$out/build.log" 2>&1
cat > "$out/env.sh" <<ENV
source /out/build/install/setup.bash
export ROS_DOMAIN_ID=$domain ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_HOME=/out/ros-home ROS_LOG_DIR=/out/probe-ros
export PYTHONPATH=/out/nav-overlay/python:\$PYTHONPATH LD_LIBRARY_PATH=/out/nav-overlay/lib:\$LD_LIBRARY_PATH
ENV
started=0
cleanup() {
  if (( started )); then
    if test -s "$out/container.id"; then
      docker exec "$(cat "$out/container.id")" bash /coop/tools/l1/stop.sh /out/live >> "$out/stop.log" 2>&1 || true
    fi
    if test -s "$out/container.id" && kill -0 "$launcher" 2>/dev/null; then
      docker stop --time 15 "$(cat "$out/container.id")" >> "$out/stop.log" 2>&1 || true
    fi
    wait "$launcher" || true
  fi
}
trap cleanup EXIT
docker run --rm --pull never --name "$name" --cidfile "$out/container.id" --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e FASTRTPS_DEFAULT_PROFILES_FILE=/dds.xml \
  -v "$cfg:/dds.xml:ro" -v "$repo:/coop:ro" -v "$out:/out" --entrypoint bash "$image" \
  -eo pipefail -c 'source /out/env.sh; exec bash /coop/tools/l1/run.sh --run /out/live --db /out/live.db --domain "$ROS_DOMAIN_ID" --profile live --external-nav' \
  > "$out/supervisor.log" 2>&1 &
launcher=$!
started=1
for ((attempt=0;attempt<85;attempt++)); do
  test ! -e "$out/live/ready" || break
  kill -0 "$launcher"
  sleep 1
done
test -e "$out/live/ready"
docker exec "$name" bash -eo pipefail -c 'source /out/env.sh
  timeout 12 ros2 param get /robot1/collision_monitor Stop.enabled
  timeout 12 ros2 topic echo /robot1/scan sensor_msgs/msg/LaserScan --once --field header --qos-reliability best_effort' > "$out/preflight-sensors.log" 2>&1
grep -q 'True' "$out/preflight-sensors.log"
rc=0
if [[ $probe_mode == destinations ]]; then
  # The host ROS overlay and repair_web provide the same path as the tablet.
  ROS_DOMAIN_ID="$domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTRTPS_DEFAULT_PROFILES_FILE="$cfg" /usr/bin/python3 "$out/probe.py" "$out/live" \
    > "$out/probe.jsonl" 2> "$out/probe.stderr" || rc=$?
else
  docker exec "$name" bash -eo pipefail -c 'source /out/env.sh; python3 /out/probe.py /out/live' \
    > "$out/probe.jsonl" 2> "$out/probe.stderr" || rc=$?
fi
printf '%s\n' "$rc" > "$out/probe.exit"
docker exec "$name" bash /coop/tools/l1/stop.sh /out/live > "$out/stop.log" 2>&1
wait "$launcher"
started=0
grep -q 'stop_observed=True' "$out/supervisor.log"
test "$rc" -eq 0
docker run --rm --pull never --network host --ipc host --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e FASTRTPS_DEFAULT_PROFILES_FILE=/dds.xml \
  -v "$cfg:/dds.xml:ro" -v "$out:/out" --entrypoint bash "$image" -eo pipefail -c 'source /out/env.sh
  timeout 12 ros2 action list -t | tee /out/external-actions.log
  grep -q "^/robot1/navigate_to_pose " /out/external-actions.log
  grep -q "^/robot1/move_to " /out/external-actions.log'
