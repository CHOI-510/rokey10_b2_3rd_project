#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "${REPAIR_TEST_UNDERLAY:?Set REPAIR_TEST_UNDERLAY to the existing V2 install}/local_setup.bash"
export ROS_LOG_DIR="$EXPERIMENT_RUN_DIR/logs/ros"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=137
repo="$PWD"
build_path=$(mktemp -d /tmp/v2-navigation-build.XXXXXXXX)
echo "Build: $build_path"
python3 --version
dpkg-query -W ros-jazzy-nav2-collision-monitor ros-jazzy-vision-msgs ros-jazzy-cv-bridge
git diff --check
git diff --binary HEAD -- . ':!experiments' > "$EXPERIMENT_RUN_DIR/config/working-tree.diff"
for path in robotics/repair_navigation/repair_navigation/vision_slowdown.py \
            robotics/repair_navigation/test/test_vision_slowdown.py \
            $(git ls-files --others --exclude-standard robotics/repair_navigation_vision); do
    git diff --no-index -- /dev/null "$path" >> "$EXPERIMENT_RUN_DIR/config/working-tree.diff" || test "$?" = 1
done
colcon --log-base "$build_path/log" build --base-paths "$repo" \
  --build-base "$build_path/build" --install-base "$build_path/install" \
  --packages-select repair_common repair_navigation repair_navigation_vision repair_bringup
source "$build_path/install/local_setup.bash"
export REPAIR_CONFIG_DIR="$repo/repair_common/config"
python3 -m pytest -q \
  robotics/repair_navigation/test/test_vision_slowdown.py \
  robotics/repair_navigation/test/test_drive_gate.py::test_vision_scales_only_after_drive_gate_accepts_command \
  repair_bringup/test/test_spawn_bringup.py::test_robot_launch_wires_isolated_escape_and_vision \
  repair_bringup/test/test_spawn_bringup.py::test_up_passes_sensor_and_rgbd_to_paired_launches
for entry in up pc_a robot; do
    ros2 launch repair_bringup "$entry.launch.py" --show-args > "$EXPERIMENT_RUN_DIR/logs/$entry-args.txt"
    for arg in sensor_odom isolated_local_escape isolated_escape_body_bounds forward_vision vision_slowdown nav_vision_weights; do
        rg -q "'$arg'" "$EXPERIMENT_RUN_DIR/logs/$entry-args.txt"
    done
done
python3 isaacpjt/repair_shop/run_sim.py --help > "$EXPERIMENT_RUN_DIR/logs/isaac-args.txt"
rg -q -- '--sensor-odom' "$EXPERIMENT_RUN_DIR/logs/isaac-args.txt"
rg -q -- '--nav-camera-depth' "$EXPERIMENT_RUN_DIR/logs/isaac-args.txt"
if ros2 run repair_navigation_vision nav_camera_detector --ros-args \
    -p "model_path:=$build_path/missing.pt" > "$EXPERIMENT_RUN_DIR/logs/detector.txt" 2>&1; then
    echo "Detector unexpectedly started without weights" >&2
    exit 1
fi
rg 'Local YOLO11n weights not found' "$EXPERIMENT_RUN_DIR/logs/detector.txt"
echo 'Installed launch arguments and detector entry point verified'
