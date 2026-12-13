#!/usr/bin/env bash
set -eo pipefail
cd /evidence
colcon build --base-paths /source/repair_interfaces > build.log 2>&1
source install/setup.bash
export REPAIR_CONFIG_DIR=/source/repair_common/config
export PYTHONPATH="/source/repair_control:/source/repair_database:/source/repair_common:/source/repair_navigation:/source/repair_manipulator:/source/repair_vision:/source/tools/d10:/dependencies:${PYTHONPATH:-}"
python3 --version
for pkg in rmf_fleet_adapter rmf_task_ros2 rclpy; do
    sed -n '/<version>/p' "/opt/ros/jazzy/share/$pkg/package.xml"
done
pids=()
cleanup() {
    local pid
    if (( ${#pids[@]} )); then
        kill -INT "${pids[@]}" 2>/dev/null || true
        for tick in {1..20}; do
            [[ -z $(jobs -pr) ]] && break
            sleep 0.1
        done
        for pid in "${pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                echo "Hard stop of isolated test child PID $pid"
                kill -KILL "$pid" 2>/dev/null || true
            fi
        done
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
"$(ros2 pkg prefix rmf_traffic_ros2)/lib/rmf_traffic_ros2/rmf_traffic_schedule" > schedule.log 2>&1 & pids+=("$!")
"$(ros2 pkg prefix rmf_task_ros2)/lib/rmf_task_ros2/rmf_task_dispatcher" > dispatcher.log 2>&1 & pids+=("$!")
for robot in robot1 robot2; do
    python3 -m repair_navigation.fake_move_to_server --ros-args -r "__ns:=/$robot" -p speed:=30.0 > "move-$robot.log" 2>&1 & pids+=("$!")
    python3 -m repair_manipulator.fake_pick_place_server --ros-args -r "__ns:=/$robot" -p duration:=0.15 > "arm-$robot.log" 2>&1 & pids+=("$!")
done
python3 -m repair_vision.fake_detect_server --ros-args -p delay:=0.1 > vision.log 2>&1 & pids+=("$!")
mkdir rmf
(cd rmf && exec timeout --signal=INT 105 python3 -u /source/tools/d10_compat/check_rmf.py) > rmf.log 2>&1 &
rmf_pid=$!
pids+=("$rmf_pid")
code=0
timeout --signal=INT 75 python3 -u /source/tools/d10_compat/check_control.py fsm > fsm.log 2>&1 || code=1
timeout --signal=INT 25 python3 -u /source/tools/d10_compat/check_control.py restart > restart.log 2>&1 || code=1
wait "$rmf_pid" || code=1
unset 'pids[-1]'
timeout --signal=INT 25 python3 -u /source/tools/d10_compat/check_control.py parameter > parameter.log 2>&1 || code=1
for logfile in fsm.log restart.log parameter.log rmf.log; do
    cat "$logfile"
done
exit "$code"
