# Source from the repository root.
: "${REPAIR_SENSOR_OVERLAY:?Set to the install directory of the selected-package overlay}"
: "${REPAIR_SENSOR_RUN_DIR:?Set to a new absolute directory for this session}"
[[ "$REPAIR_SENSOR_RUN_DIR" = /* ]]
source /opt/ros/jazzy/setup.bash
if [[ -n ${REPAIR_SENSOR_UNDERLAY:-} ]]; then
    source "$REPAIR_SENSOR_UNDERLAY/setup.bash"
fi
source "$REPAIR_SENSOR_OVERLAY/local_setup.bash"
export ROS_DOMAIN_ID=138 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
