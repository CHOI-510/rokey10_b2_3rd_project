source /tmp/ros.sh; export ROS_DOMAIN_ID=83 QT_QPA_PLATFORM=offscreen PYTHONPATH=$PWD/repair_gui:$PYTHONPATH; rm -f /tmp/g.db*
env --default-signal=INT ros2 launch repair_bringup fake_all.launch.py gui:=false equipment:=true cooperative_transport:=true apply_demo_inventory:=true db_path:=/tmp/g.db > /tmp/g.log 2>&1 & P=$!
sleep 12; timeout 150 python3 ${1:-/tmp/gm/click.py} 2>&1 | grep -v "propagate\|XDG"; r=${PIPESTATUS[0]}; kill -INT $P; sleep 5; exit $r
