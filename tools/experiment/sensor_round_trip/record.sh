#!/bin/bash
set -eo pipefail
base=$(cd "$(dirname "$0")" && pwd)
source "$base/env.sh"
export ROS_DISTRO=jazzy ROS_DOMAIN_ID=138 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 - "$base" "$@" <<'PY'
import os
import sys
sys.path.insert(0,'tools/experiment')
import record_run
record_run.generate_plots=lambda *args: None
base,name,*cmd=sys.argv[1:]
runtime=os.environ['REPAIR_SENSOR_RUN_DIR']
sys.argv=['record_run.py','run','--output',runtime+'/results','--experiment',name,
          '--purpose','robot1 장거리 주행 및 정밀 주차 진단','--condition','Headless 기본 스폰, GT 평가 전용, 기존 안전 및 정합 기준','--isaac-version','IsaacSim16']
for config in ('launch_integrated.sh','measure.sh','drive.py','precision_sensor.yaml','nav2_sensor_limits.yaml','env.sh','realign_table_surface.py','round_trip_once.sh','route_view.py'):
    sys.argv.extend(['--config',base+'/'+config])
for config in ('repair_common/config/locations.yaml',
               'robotics/repair_navigation/params/nav2_params.yaml','robotics/repair_navigation/params/ekf_sensor.yaml',
               'robotics/repair_navigation/params/robot1_wheel_kinematics_lateral_validation.yaml'):
    sys.argv.extend(['--config',config])
sys.argv.extend(['--log',runtime+'/nav2.log','--log',runtime+'/isaac-launch.log','--',*cmd])
raise SystemExit(record_run.main())
PY
