# robot1 센서 기반 GUI 왕복 검증

최신 unified 환경, robot1, Isaac Sim 5.1 GUI와 ROS 2 Jazzy를 사용한다. 아래 명령은 저장소 루트에서 실행한다. GPU와 DDS 도메인 138에 같은 로봇의 중복 세션이 없어야 한다.

~~~bash
source /opt/ros/jazzy/setup.bash
export REPAIR_SENSOR_UNDERLAY=/absolute/path/to/team-underlay/install
source "$REPAIR_SENSOR_UNDERLAY/setup.bash"
scratch=$(mktemp -d)
colcon --log-base "$scratch/log" build --build-base "$scratch/build" \
  --install-base "$scratch/install" --packages-select \
  repair_common repair_interfaces repair_manipulator repair_navigation repair_bringup
export REPAIR_SENSOR_OVERLAY="$scratch/install"
export REPAIR_SENSOR_RUN_DIR="$scratch/robot1-gui"
bash tools/experiment/sensor_round_trip/launch_integrated.sh
bash tools/experiment/sensor_round_trip/round_trip_once.sh
~~~

정차를 확인하고 별도 LiDAR 재정렬에 성공하면 목적지에 한 번 재접근한다. lift_1_wait가 통과하면 charge_A로 복귀한다. MoveTo 정상 종료와 GT 기준 연속 1 sim s 최대 오차 10cm·3° 이하면 통과다. GT는 평가에만 사용하며, 검증 종료 후 Isaac Sim과 Nav2는 유지한다.

[검증 기록](../../../experiments/robot1_sensor_gui_20261215/README.md). PR용 스크립트의 경로 이식은 정적 검사를 했으며, 물리 시험은 반복하지 않았다.
