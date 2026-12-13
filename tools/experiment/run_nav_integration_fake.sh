#!/usr/bin/env bash
# Fake/CPU navigation topology check. Usage (through record_run.py):
#   run_nav_integration_fake.sh two|four_spawn_two_drive|four_independent
# Sourced Jazzy + repo overlay required. No Isaac/GPU. Fake MoveTo has no physics.
set -u
: "${EXPERIMENT_RUN_DIR:?Run through tools/experiment/record_run.py}"
scenario=${1:?scenario}
logs="$EXPERIMENT_RUN_DIR/logs"; mkdir -p "$logs"
case "$scenario" in
  two)                  drive=(robot1 robot2); launch_robots=robot1,robot2 ;;
  four_spawn_two_drive) drive=(robot1 robot2); launch_robots=robot1,robot2 ;;
  four_independent)     drive=(robot1 robot2 robot3 robot4); launch_robots=robot1,robot2,robot3,robot4 ;;
  *) echo "unknown scenario $scenario" >&2; exit 2 ;;
esac
pids=()
start() { local name=$1; shift; env --default-signal=INT "$@" >"$logs/$name.log" 2>&1 & pids+=($!); }
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done; wait 2>/dev/null; }
trap cleanup EXIT
start pc_a ros2 launch repair_bringup pc_a.launch.py use_fake:=true robots:="$launch_robots"
start pc_c ros2 launch repair_bringup pc_c.launch.py use_fake:=true
start pc_b ros2 launch repair_bringup pc_b.launch.py gui:=false db_path:="$EXPERIMENT_RUN_DIR/logs/nav_fake.db"
sleep 12
status=0
python3 tools/experiment/check_navigation_graph.py --control --seconds 8 "${drive[@]}" \
  >"$logs/graph_all_registered.log" 2>&1 || status=1
python3 tools/experiment/check_navigation_graph.py --seconds 4 "${drive[@]}" >"$logs/graph_drive.log" 2>&1 || status=1
# Robots outside the drive set must NOT answer MoveTo (action clients alone appear in the graph).
python3 tools/experiment/check_move_to_servers.py robot1 robot2 robot3 robot4 >"$logs/servers.json" 2>&1
for r in robot1 robot2 robot3 robot4; do
  want=0; [[ " ${drive[*]} " == *" $r "* ]] && want=1
  served=0; python3 -c "import json,sys;sys.exit(0 if json.load(open('$logs/servers.json'))['$r'] else 1)" && served=1
  echo "$r move_to_server_answers=$served expected=$want" | tee -a "$logs/served.log"
  (( served == want )) || status=1
done
python3 - "$logs/pc_b.log" <<'PY' | tee -a "$logs/served.log"
import re, sys
text = open(sys.argv[1], encoding="utf-8", errors="replace").read()
print("control registers four robots:", "로봇 4대(robot1,robot2,robot3,robot4)" in text)
PY
targets=(); locs=(${MOVE_LOCATIONS:-stock_wait tool_rack_wait waste_wait lift_1_wait})
i=0; for r in "${drive[@]}"; do targets+=("$r=${locs[$i]}"); i=$((i+1)); done
python3 tools/experiment/check_gpu_move_to.py "${targets[@]}" >"$logs/move_to.log" 2>&1 || status=1
cat "$logs/move_to.log" | tail -5
exit $status
