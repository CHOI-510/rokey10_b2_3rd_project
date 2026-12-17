# 교육장 GPU A 인수

기준은 Draft #112 `a4ac9fe` 기반 별도 통합 후보이다. [좌표 정적 검사](PR116_PARKING.md), [팀원 기능 추적](FEATURES.md), [인수 도구 검증](VALIDATION.md)을 함께 사용한다. 아래 명령은 교육장 담당자가 실행한다.

## 기존 설치 확인

1. GPU A에서 Isaac 설치의 실제 경로를 `ISAAC_DIR`로 지정한다. `python.sh` 실행 권한과 `exts/isaacsim.ros2.bridge/jazzy/lib`를 확인한다. `nvidia-smi`로 할당 GPU와 현재 여유 메모리를 확인한다. GPU 경로, 모델 가중치, 보정 파일은 현장 파일에서 가져온다.
2. 양쪽 PC에서 같은 V2 커밋의 Jazzy와 설치 overlay를 사용한다. 기본 overlay는 `.v2-build/install`이며 별도 설치는 `REPAIR_BUILD_DIR`로 지정한다. `ROS_DOMAIN_ID`는 두 PC에 같은 값, RMW는 `rmw_fastrtps_cpp`를 사용한다. 분산은 Common 배치와 Fast DDS 유선 IP를 실제 NIC와 대조하고 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 해제한다. Isaac은 저장소의 `fastdds_whitelist.xml`을 사용한다.
3. 모델 파일은 실행 역할이 있는 PC에 둔다. 주행용 체크포인트는 `REPAIR_NAV_VISION_WEIGHTS`로 지정한다. 공구·판매는 각각 `REPAIR_TOOLBOX_WEIGHTS`, `REPAIR_RETAIL_WEIGHTS`와 Jazzy 3.12 호환 `REPAIR_VISION_PYTHON`을 사용한다. 범퍼 AI를 시연하면 협동 실행기의 `COBOT3_SEG13_WEIGHTS`, `COBOT3_SEG13_PYTHON`과 해당 마커·에셋을 준비한다. 조작 Detect의 `SEG13_WEIGHTS`는 별도 설정이다.
4. 센서 명령에는 실제 장면의 `SENSOR_CONFIG`와 `WHEEL_CONFIG`를 함께 사용한다. 아래 검사는 4개 휠 이름·순서와 행렬 형식을 대조한다. 검증된 robot1 예제 위치는 `isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml`, `robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml`이다. 해당 파일이 현장에 맞는지 먼저 확인한다. 이 한 쌍을 3~4대 센서 설정으로 재사용하지 않는다.

```bash
export ROS_DOMAIN_ID=141
source /opt/ros/jazzy/setup.bash
source "${REPAIR_BUILD_DIR:-$PWD/.v2-build}/install/local_setup.bash"
bash tools/training_handoff/check_host.sh gpu-a toolbox navigation
# 관제 PC에서는 다음 명령만 사용
bash tools/training_handoff/check_host.sh ops

# 승인 체크섬을 확보한 다른 모델의 선택 검사
python3 tools/training_handoff/check_models.py toolbox --sha256 "toolbox=$TOOLBOX_SHA256"
```

`check_host.sh`는 운영 에셋 검증에 기존 `./run.sh check`를 호출한다. 선택적 USD 조합은 OpenUSD가 있는 별도 CPU Python으로 `tools/system_v2/preflight.py --usd`를 사용할 수 있다. `check_models.py`의 `PRESENT CHECKSUM_UNVERIFIED`는 파일과 계산된 해시만 확인했다는 의미다. 모델 클래스와 태스크는 공급 전 승인 모델 명세와 비교한다. 조작 모델은 A/B 또는 retail의 segmentation, 전방 D455는 사람·자동차 detection이다.

## 실행 선택

아래 배열과 표의 인자를 조합한다. `--headless`는 자동 Play와 함께 렌더링을 유지한다. 한 번에 시연 하나를 띄우고 종료를 확인한 뒤 다음으로 전환한다.

```bash
session="$(mktemp -d /tmp/repair-demo-141.XXXXXXXX)"
base=(./run.sh system --domain 141 --headless --tray-profile pocket --db-path "$session/demo.db")
sensor=(--sensor-config "$SENSOR_CONFIG" --wheel-kinematics-file "$WHEEL_CONFIG")
```

| 시연 | 실행 |
| --- | --- |
| robot1 기존 설정 | `"${base[@]}" --robots 1` |
| robot1 공급·회수 | `"${base[@]}" --robots 1 --toolbox-supply-only --toolbox-direct-approach` |
| 센서 주행 | `"${base[@]}" --robots 1 "${sensor[@]}"` |
| 원거리 선제 회피 | `"${base[@]}" --robots 1 --nav-profile anticipatory` |
| 돌발 장애물 격리 회피 | `"${base[@]}" --robots 1 "${sensor[@]}" --isolated-local-escape --isolated-escape-body-bounds="$VERIFIED_STOWED_BOUNDS"` |
| 전방 YOLO | `"${base[@]}" --robots 1 --forward-vision` |
| RGB-D 감속 | `"${base[@]}" --robots 1 "${sensor[@]}" --forward-vision --vision-slowdown` |
| 3대 / 4대 기본 주행 | `"${base[@]}" --robots 3` 또는 `"${base[@]}" --robots 4` |
| GPU A + 관제 PC | GPU A에서 `"${base[@]}" --layout two --host gpu_a --robots 3`. 관제 PC에서는 아래 명령. |

```bash
./run.sh system --layout two --host ops --robots 3 --domain 141 --tray-profile pocket
```

`anticipatory`는 V2 공통 footprint에 로컬 10 m, MPPI 64스텝, 인플레이션 0.85 m 및 더 넓은 Stop 영역을 적용한다. #113 원본의 별도 YAML은 로컬 6 m, MPPI 48스텝, 인플레이션 1.0 m, 스캔 장애물 최소 거리 0.15 m를 썼다. 원본과 유사한 비교를 하려면 센서 명령에 다음 옵션을 더하고, 현재 장면에서 검증된 파일만 선택한다. 전용 Nav2 파일은 프로파일보다 우선한다.

```bash
--scan-refine --terminal-recovery --nav2-params-file "$NAV2_PARAMS" --move-to-params-file "$MOVE_TO_PARAMS"
```

격리 회피는 robot1 전용 장면에서 검증된 수납 외곽 `[xmin,ymin,xmax,ymax]`를 m 단위로 전달한다. 검증된 값이 없으면 해당 실행은 보류한다. 이 옵션은 운영 다중 로봇 세션의 회피 구간 중재를 제공하지 않는다. 별도 Isaac을 쓰는 경우 `up.launch.py isaac:=false`와 대응되는 Isaac의 `--sensor-odom --sensor-config ...`, `--nav-camera` 또는 `--nav-camera-depth`를 직접 맞춘다. `./run.sh vision --role navigation`은 상태 진단 진입점이며 실제 YOLO는 system의 `--forward-vision`으로 연다.

## 움직이기 전과 시연 중 확인

```bash
./run.sh check --runtime --robots robot1 --timeout 12
python3 tools/experiment/check_navigation_graph.py robot1 --control --sensor
python3 tools/training_handoff/check_live.py robot1 --sensor --vision --rgbd --cctv
```

실제로 켠 기능에만 `--sensor`, `--vision`, `--rgbd`, `--escape`, `--cctv`를 지정한다. `check_navigation_graph.py`의 `--control`은 관제 노드가 있는 세션에서 사용한다. 기존 그래프 도구는 액션 유형, 제어 연동과 TF 발행자 중복을 본다. 실행 전 확인에서는 서비스나 클라이언트 이름만 보지 말고 `ros2 action info /robot1/move_to`, `ros2 action info /robot1/pick_place`로 각 서버 1개를 확인한다.

추가 도구는 Nav2 lifecycle, 최근 센서 샘플, AMCL/로봇 및 카메라 TF, 속도 출력 소유자, 중복 노드 이름, `drive_ready`, 수납 ACK·busy·load, 영상 토픽 수신을 확인한다. 정차·빈 그리퍼 상태에서 실행한다. `--max-sensor-age`는 현장 launch의 검증된 신선도 요구와 맞춘다. CameraInfo·RGB·깊이의 크기와 frame 통과는 등록 상태를 확인하는 1차 검사다. 실제 RGB-D 거리 정확도, 물체 미검출과 프레임 정합 문제는 현장 장면에서 본다.

공급·회수 및 두 상자 묶음 프로파일에서는 별도 터미널에서 같은 도메인·overlay를 사용한다. 시연 DB가 비어 있을 때 팀 운영 절차에 따라 `ros2 run repair_control cli inventory apply-demo`를 한 번 실행한다.

```bash
./run.sh scenario toolbox_supply --item toolbox_A
# 공급 완료 및 작업대 인계 확인 후
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1
```

전방 비전은 `nav_cam/detections`의 실제 클래스 0/2 확인 뒤 진행한다. 감속은 동일 경로에서 `cmd_vel_monitored` 대비 `cmd_vel`을 비교하고, LiDAR Stop에서 0 m/s를 확인한다. 검출기·RGB-D가 유실돼도 기존 LiDAR 주행은 유지되므로 카메라 검증은 일반 `READY` 판정에 맡기지 않는다. 범퍼·회수·3/4대·분산은 단일 로봇 확인 이후 별도 절차로 기록한다.


## 현장 단계와 합격 조건

터미널 A는 기동과 로그, B는 읽기 진단 및 요청에 사용한다. 각 시나리오의 마지막 ACK를 확인하고 A에서 Ctrl-C로 세션을 내린다. 다음 시나리오는 새 임시 DB가 필요한 경우에만 위 `session`을 다시 만들고 `base` 배열을 갱신한다. 실패 직후 작업 중인 DB를 지우거나 새 요청을 넣지 않는다. 분산 시 DB 경로는 관제 PC에 둔다.

| 순서 | 실행·기대 신호 | 실패 진단과 종료 조건 |
| --- | --- | --- |
| 1 환경·모델·에셋 | `bash tools/training_handoff/check_host.sh gpu-a toolbox navigation`; 파일·체크섬·overlay 확인 | 파일 또는 인터프리터 오류 시 기동 전 중단. 토픽이 나오기 전에 실제 시연 PASS를 기록하지 않는다. |
| 2 robot1 공급 | A에서 위 공급·회수 프로파일, B에서 `./run.sh scenario toolbox_supply --item toolbox_A` | `/work/request` → MoveTo → Detect → PickPlace 및 `arm_result`. `cli status`로 SUCCESS·재고 감소·수납 ACK 확인. |
| 3 robot1 회수 | 같은 세션에서 `ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1`. 묶음은 A/B를 각각 공급하고 A의 기동 옵션에 `--toolbox-batch-cleanup` 추가. | `/ops/command`, 인계 기록·재고 원복 확인. 홈 걸림/슬롯 미확인은 정지·격리 후 현장 확인. |
| 4 센서 주행 | 센서 프로파일 기동 후 `ros2 run repair_control cli summon robot1 lift_1_wait`. `/robot1/imu`, `wheel_states`, `odometry/filtered`, TF 확인. | `check_live.py robot1 --sensor`, `/robot1/move_to_server/drive_ready`. IMU 실패는 publisher·프레임·sim stamp·수신 공백·시간 역행부터 본다. |
| 5 돌발 회피 | 검증된 독립 장면과 수납 외곽으로 격리 회피 프로파일 실행 | 정상 Stop → 전용 monitor → Nav2 재개를 기록. `check_live.py robot1 --sensor --escape`로 Active·전용 출력 확인. 공간이 막히면 취소·정지한다. |
| 6 선제 우회 | 센서 또는 기존 주행과 `--nav-profile anticipatory` 조합으로 동일 경로 비교 | 플래너/코스트맵과 `cmd_vel_monitored`를 확인한다. 회피·감속과 조건을 섞지 않고 장면을 초기화한 뒤 비교한다. |
| 7 YOLO·RGB-D 감속 | A에서 `--forward-vision --vision-slowdown`, B에서 `check_live.py robot1 --vision --rgbd` | `nav_cam/detections` 클래스 0/2, 가까운 객체에서 보조 50%, LiDAR Stop에서 0, 검출 유실 후 회복 기록. |
| 8 트레이 임의 빈자리 | 기본 공급 경로에서 다른 물품이 이미 놓인 시험 작업대를 사용해 깊이·IK 결과를 확인한다. | PickPlace ACK와 실제 놓인 자리를 대조한다. 먼자리 진입은 검증 프로파일 없는 경우 BLOCKED. 준비된 경우 구역 잠금, `toolbox_drive_ready`, 원위치·수납 ACK까지 확인. |
| 9 흡착 | 현재 기본 프로파일에서 재고박스 요청 거부를 확인한다. 승인 모델·실측 프로파일·capability 확보 후 `ros2 run repair_control cli request stock_box_l --workplace lift_1 --robots robot3`. | 구동 전 실제 robot3 SurfaceGripper와 투영 관측 매칭 확인. 부착 대상·해제·트레이 안착을 모두 확인할 때까지 BLOCKED. |
| 10 2대 동시 | `"${base[@]}" --robots 2 --toolbox-supply-only`. 서로 다른 작업장에 A/B 요청. | `check_navigation_graph.py robot1 robot2 --control`, 예약과 두 개의 독립 MoveTo/PickPlace/TF 확인. 실패 작업 취소 후 상대 작업의 상태를 확인한다. |
| 11 협동 범퍼 | `"${base[@]}" --robots 2 --cooperative-transport`와 `ros2 run repair_control cli request front_bumper --workplace lift_1 --robots robot1,robot2`. | 실제 구역·장비·범퍼 파지 및 pose 캘리브레이션이 선행 조건. #116 대체 좌표는 사용하지 않는다. 실패면 비상정지 후 상태를 확인한다. |
| 12 3·4대 | `"${base[@]}" --robots 3` 또는 `--robots 4`로 별도 세션 | 4개의 액션 서버와 활성 설정에 맞는 TF·publisher를 확인한다. 단일 센서 보정 파일을 복제하지 않는다. |
| 13 분산 | 위 `--layout two`와 `--host gpu_a/ops` 명령, 양쪽 도메인 141 | 각 PC에서 `ros2 node list`, 관제 측 `cli status`; `/control/status` 활성 발행자 하나. 종료할 때 관제와 GPU A를 모두 내린다. |
| 14 UI·DB·장비 | `--gui --web`로 기동. 주소는 관제 PC의 기본 웹 포트 8080. 테스트 요청 1건, 장비는 먼저 관제 상태 확인. | GUI/Web·DB 작업 ID, 재고·예약과 장비 상태를 동일 작업 기준으로 대조한다. 차량/리프트 정지 ACK를 확인한다. |
| 15 취소·정지·복구 | `ros2 run repair_control cli cancel <task-id>`, 필요 시 `ros2 run repair_control cli estop on`. | 취소 응답과 0 속도, 팔 수납/적재·Drive Gate를 확인한다. 상태 불명확하면 격리 유지. `estop off`만으로 이전 동작 재개를 합격 처리하지 않는다. |

표의 `cli status`는 `ros2 run repair_control cli status`다. 테스트 장면마다 영상·명령·토픽 및 Run ID를 기록한다. 이 표의 GPU A 물리 단계는 CPU 검증 결과와 별개다.
