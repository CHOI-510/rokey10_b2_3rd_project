# repair_navigation · 주행

> 기준: main (2026-12-16 · #93 머지 후). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

`/robotN/move_to`는 map 기준 x·y(m)와 yaw(rad)를 받는다. 실제 서버는
Nav2 접근이 성공하면 TF와 필터 odometry를 확인하며 마지막 정차를 보정한다.
위치·자세가 정차 범위에 들어오고 저속 상태를 1초 유지한 뒤 성공을 반환한다.
보정 명령은 Nav2 velocity smoother와 collision monitor를 거친다.
보정 제한시간 초과, 측위 신호 단절, 취소 시 정지 명령을 보내고 액션을 종료한다.

MoveTo 의 `mode` 는 `TRANSIT`(Nav2 도착으로 끝), `WAIT`(Nav2 도착 후 필터 오도메트리로 연속 1초 정지 확인), `FINAL`(위의 정밀 정차)이다. 빈 값은 `FINAL`, 그 외 값은 거절한다. 관제와 RMF adapter 기본값은 mode 를 비워 보내므로 작업 흐름은 지금 모두 `FINAL` 이다. 검증은 단위 시험(`test/test_move_to_modes.py`)까지이며 실주행 기록은 저장소에 없다.

```bash
ros2 launch repair_bringup robot.launch.py ns:=robot1 fake_nav:=false fake_manip:=true
ros2 action send_goal /robot1/move_to repair_interfaces/action/MoveTo '{x: -8.5, y: -8.0, yaw: 1.570796}'   # charge_A
```

Isaac은 `odom`과 레이저 정적 TF를 발행한다. EKF는
`odometry/filtered`와 `odom → base_link`를 발행하고, AMCL은
`map → odom`과 관제용 `amcl_pose`를 발행한다. 세 TF 프레임에 로봇 이름
접두사를 붙이지 않는다. 정차 보정은 기본으로 TF를 사용하며
launch에 `scan_refine:=true`를 주면 선택형 LiDAR 지도 정합을 사용한다.

`ground_truth_localization`은 별도 비교용 실행 파일이다. 월드 기준
`ground_truth/odom`을 공급하고 AMCL의 map TF 및 자세 발행을 중단한 비교
실행에서만 사용한다. 기본 통합 launch는 AMCL을 사용한다.

## 1차 목표 (12/14) · 우현

> 12/14 기준 계획 기록이다. 지금 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지).

- [ ] robot1 · robot2 namespace Nav2 · `pc_a.launch.py robots:=robot1,robot2`. AMCL 초기 위치는 `robot.launch.py` 가 로봇마다 충전소(`charge_A~D`)로 넣어 준다 (예전엔 nav2_params 하나라 전부 charge_A) → 복제 로봇 측위 확인
- [ ] robot1 · robot2 **동시 주행** · 서로 회피 (장소 겹침은 관제 `reservations` 가 막고, 통로 회피는 Nav2)
- [ ] `locations.yaml` 의 `stock` · `waste` · `*_wait` 실제 좌표 (지금 임시값) → `./test.sh`
- [ ] 새 지도 정차 지점 실측 (`locations.yaml` 의 `status: provisional` · 작업장 대기 칸은 `bumper_rack_park_1/2` · `lift_N_wait`)
- [ ] 라이다 자기 팔 필터 → collision_monitor 재활성 (0.5차 임시로 끔)
- [ ] 작업장 출발 버벅임 · tool_rack 정차 거리
- [ ] (상엽님과) 차량 동선 실제 좌표 → `locations.yaml` 의 `zones.*.rect` · 동선을 가로질러 가는 장소는 `places` 에. 충전소 · `*_wait` 는 구역 밖
- [ ] 완료 기준: `fake_manip:=true` 로 robot1 · robot2 가 stock / tool_rack → lift_1_tray → 충전소 동시 MoveTo 성공

실행 순서 · 다른 파트 할 일: [docs/MERGE.md 「1차」](../docs/MERGE.md)

## 1차 이후 · 주행 비전 · RMF

정밀 주차(트레이 앞 마커 · 마지막 30 cm 보정)와 카메라 장애물은 [로드맵 「비전」](../docs/ROADMAP.md#비전--셋으로-나눔). 2차: 관제가 잠근 동선 구역을 **Nav2 Keepout Filter** 마스크로 받아 경로가 구역을 피하게 ([장비 · 동선 잠금](../docs/EQUIPMENT.md#동선-잠금-차량)).
Open-RMF(L1~L3)는 fleet adapter가 `/robotN/move_to`를 호출한다. `rmf.launch.py`는 pin `c388eb398faa7c73dae57dc5ccd96a979b3b572d`의 `move_mode_enabled`를 기본으로 켜서 itinerary 경유점에 `TRANSIT`, 최종점에 `FINAL`을 전달한다. `TRANSIT`은 추가 terminal alignment를 건너뛰지만 Nav2의 waypoint별 `NavigateToPose`를 연속 경로로 바꾸지는 않는다. 이동 전체 경로를 합치는 기능은 adapter와 action 계약 확장이 필요하다.
# Sensor odometry (experimental)

기존 Ground Truth 주행은 기본값으로 유지한다. 센서 경로는 `robot.launch.py`
또는 `pc_a.launch.py`에 `sensor_odom:=true`를 지정해야 선택된다. 현재 기본
`params/wheel_kinematics.yaml`은 실제 바퀴 정보가 비어 있어 실행이 명확한
오류로 거부된다. USD/실측으로 네 wheel joint 이름과 순서를 확인하고,
행렬의 각 행을 `[vx(m/s), vy(m/s), wz(rad/s)]` → joint 속도(rad/s) 계수로
채운 별도 YAML을 `wheel_kinematics_file:=/path/to/calibrated.yaml`로 전달한다.
ROS 파라미터 배열은 평탄한 12개 row-major 값으로 기록한다(연속 3개가 각 wheel 행).
테스트의 synthetic 행렬은 calibration이 아니며 기본 설정으로 쓰면 안 된다.

`wheel_states`에서 설정한 네 관절의 속도를 읽어 pseudoinverse로 twist를
복원하고 `/robotN/wheel/odom`을 발행한다. 속도 배열이 없으면 위치 변화와
유효한 timestamp로 바퀴 속도를 계산한다. `/robotN/odom` Ground Truth는 EKF
입력에서 제외하고 비교용으로 남긴다. wheel node는 TF를 발행하지 않는다.
센서 모드 EKF만 `odom → base_link`를 발행하고 AMCL은 `map → odom`을 유지한다.
EKF의 초기 covariance와 `max_dt`는 보정 시작점이며 튜닝되지 않았다.
Isaac 검증은 robot1 한 대의 GUI 왕복 1회(charge_A → lift_1_wait → charge_A)까지다. 시험용 계수 `params/robot1_wheel_kinematics_lateral_validation.yaml` 과 `scan_refine:=true` 로 두 목적지 최대 오차 9.45 cm · 0.19° 였고, 두 목적지 모두 첫 접근은 Scan Refinement 대응점 부족으로 중단돼 재정렬 뒤 끝났다 ([기록](../experiments/robot1_sensor_gui_20261215/README.md) · [재현](../tools/experiment/sensor_round_trip/README.md)). 반복 · 다로봇 · 다른 로봇의 기구학 계수 · smoke 는 미검증이다.

## Robot1 LiDAR ICP와 3축 EKF 융합

Jazzy에서 workspace 의존성을 설치하고 새 설치 환경을 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro jazzy
colcon build --packages-up-to repair_bringup
source install/local_setup.bash
```

RTAB-Map ICP 실행 파일은 `rtabmap_odom/icp_odometry`다. Jazzy apt로 직접 설치할 때 패키지 이름은 `ros-jazzy-rtabmap-odom`이다. 설치 후 `ros2 pkg executables rtabmap_odom`에서 실행 파일을 확인한다.

`robot.launch.py`와 `pc_a.launch.py`의 `lidar_icp:=true`는 `sensor_odom:=true`에서 사용한다. 기본값은 false다. ICP는 로봇별 `scan`을 읽어 `lidar/odom`을 발행한다. EKF만 `odom → base_link` TF를 발행하며, LiDAR의 vx·vy·wz와 기존 바퀴·IMU 항목을 사용한다. Robot1 시험 설정에 Encoder twist 유효 축 분산 10배와 IMU yaw rate 분산 100배를 기록했다. 다른 로봇은 교정된 자체 입력 설정을 사용한다.

```bash
ros2 launch repair_bringup robot.launch.py ns:=robot1 sensor_odom:=true lidar_icp:=true \
  wheel_kinematics_file:="$(ros2 pkg prefix --share repair_navigation)/params/robot1_wheel_kinematics_lidar_icp.yaml"
```

Isaac Robot1 센서 옵션의 입력은 저장소의 `isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml`이다. 자동 재정렬은 MoveTo의 `terminal_recovery` ROS 파라미터를 활성화하고 `scan_refine:=true`와 검증된 참조면을 제공할 때 사용한다. 실패 원인이 지원되는 경우 기존 안전 경로로 재정렬한 뒤 동일 목적지에 다시 접근하고 10 cm·3°·1 sim s의 정차 기준을 평가한다. 최신 장면에서 해당 참조면과 목적지 주행은 검증 대기다.

검증용 launch 설정과 분석기는 `tools/experiment/sensor_round_trip/lidar_map_validation/`에 있다. 기존 지도와 최신 USD의 비교는 `experiments/robot1_lidar_map/README.md`에 기록했다. 갱신 지도는 `maps/shop.yaml`의 AMCL 단면과 `maps/shop_collision.yaml`의 Nav2/RMF 충돌 투영을 사용한다. Unified의 정지 정합과 최초 주행 승인 실패는 `experiments/robot1_lidar_map/unified_5cm/README.md`에서 확인한다.
