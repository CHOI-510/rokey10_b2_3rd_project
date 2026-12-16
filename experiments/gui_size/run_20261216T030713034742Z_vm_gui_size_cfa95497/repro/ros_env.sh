export MAMBA_ROOT_PREFIX=/opt/mm/root; eval "$(/opt/mm/bin/micromamba shell hook -s bash)"; micromamba activate ros
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR=/tmp/roslog
[ -f /tmp/ws/install/setup.bash ] && source /tmp/ws/install/setup.bash
