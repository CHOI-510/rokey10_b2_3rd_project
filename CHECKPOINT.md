# System V2 통합 체크포인트

| 항목 | 운영 상태 |
|---|---|
| #52 `1225d69` | Pocket 선택 시 robot1·2는 UR10e/2F-140과 공구 홈, robot3은 UR10e/4컵 흡착과 박스 홈을 사용한다. stable 롤백과 선택 robot4를 유지한다. |
| #106 `a575b28`, #109 `92b699e`, #110 `3ce1ad8` | 기존 정면 관측·공급 Skill과 직접 근접 접근 운영 경로 유지. 이번 변경의 실제 파지와 접근은 미검증. |
| #111 `97f50e5` | 0.45 m 정리대 장면 유지. 작업대 사선 관측 및 요청형 CLEANUP. 선택 옵션은 A/B를 새 관측으로 각각 확인한 뒤 두 전용 슬롯에 적재해 한 번에 운송한다. 슬롯 재파지 실패는 격리한다. 한 프레임 다중 검출과 홈 걸림 복구 이관은 남아 있다. |
| #114 `c36e2c0` | 원본 깊이·빈자리 탐색 공유. 현재 정차 위치에서 가까운 후보부터 최대 8개를 검사하며, 상승·해제 IK를 통과한 자리에만 배치한다. 파지 중 허가된 베이스 접근과 복귀는 주행 제어권·안전 운반 자세 인수 후 연결한다. |
| #116 `2ad986f` | 28개 정차 좌표는 후보 유지. 측정 장면 `08f062f`의 USD와 운영 USD가 다르며 운영 좌표 변경 없음. |
| #118 `8dbd672` | 원본 실험 기록 22개와 오프라인 손목 비교 스크립트 1개를 V2 경로에 보존했다. 모델 설정 분리 유지. |
| 흡착 | 독립 실행의 부착 대상·해제 확인을 공유하며 운영 수납 인계에서도 Open 및 부착 목록 비어 있음을 요구한다. 단독·운영 공통 스킬 진입점에서 미보정 흡착을 차단한다. 실운영 재고박스 요청은 배정·이동 전에 거절한다. MoveIt 보류. |
| 기존 기능 | 범퍼 협동 운반 선택 옵션, 리프트, 차량 입출고, GUI·Web·SQLite 경로 유지. CCTV 4채널은 영상 송출용이다. 지게차는 기존 main의 #64 제외 상태. |

## 운영 장면과 실행기

Standalone과 운영 Isaac의 정비소는 `repair_common/config/assets.yaml`의 `environment_setting_robot1_nav_05.usd`를 참조한다. 장면·트레이 에셋의 출처 SHA와 SHA-256은 같은 파일에 있다. 위치·품목·트레이는 `repair_common/config`, 예약·FSM·요청 이력은 `operations/repair_control`, ROS 액션·Detect는 `robotics`, 공통 물리 Skill은 `isaacpjt/repair_shop`, 설비는 `facility`, GUI/Web은 `applications`에 있다. 작업대 사선 관측은 Detect → WristScan → 공통 Observation을 사용하고, 하역은 PickPlace Action → SkillExecutor → 작업대 깊이·빈자리 구현을 사용한다.

기존 0.80 m 정리대 충돌 형상은 0.60 m LiDAR 단면에 걸렸고 #111의 0.45 m 정리대는 단면 아래에 있다. 이전 변환만 복원한 대조 장면은 기존 지도와 일치했다. 투영에서 실제로 사라진 1,565개 셀만 기존 레이저 지도에서 해제했다. 10 cm 허용 오차를 반영한 기존 지도 전용 불일치 1,385개가 0개가 됐다. 높이 범위 안전 지도는 그대로 사용한다.

## GPU A 인수

ROS Jazzy 및 빌드된 overlay 기준. 모델 경로는 실제 파일의 절대경로로 설정한다. 컨트롤 PC에도 ROS overlay가 필요하다.

```bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
export ISAAC_DIR=/absolute/path/to/isaacsim
export REPAIR_VISION_PYTHON=/absolute/path/to/vision-venv/bin/python
export REPAIR_TOOLBOX_WEIGHTS=/absolute/path/to/toolbox_AB_seg_best.pt
export REPAIR_RETAIL_WEIGHTS=/absolute/path/to/retail_3cls_seg_best.pt
export SEG13_WEIGHTS=/absolute/path/to/seg13/best.pt
export ROS_DOMAIN_ID=141
./run.sh system --robots 1 --domain 141 --headless --tray-profile pocket --toolbox-supply-only --toolbox-direct-approach
```

같은 overlay와 도메인을 적용한 다른 터미널에서 공급 완료 뒤 회수를 요청한다. 빈 시연 DB에는 요청 전 `ros2 run repair_control cli inventory apply-demo`를 한 번 사용한다.

```bash
./run.sh check --runtime --robots robot1 --timeout 120 --wait-ready
./run.sh scenario toolbox_supply --item toolbox_A
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1
```

- 독립 Skill은 [단독 플랜 생성 및 실행](experiments/pr112_followup/report.md#공통-skill로-정면-인식부터-pocket까지)의 `./run.sh standalone --live --headless --plan /tmp/toolbox-A-live.yaml --tray-profile pocket --domain 141`를 사용한다.
- 통합 3대는 `./run.sh system --robots 3 --domain 141 --headless --tray-profile pocket`. 선택 4대는 같은 명령에서 `--robots 4`.
- 분산은 GPU A에서 `./run.sh system --host gpu_a --robots 3 --domain 141 --headless --tray-profile pocket`, 관제 PC에서 `./run.sh system --host control --robots 3 --domain 141 --tray-profile pocket`. 공통 DDS 설정을 적용하고 localhost 전용 검색을 해제한다.
- 기본 기존 주행을 사용한다. robot1 센서 주행은 단일 로봇 system 명령에 `--sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml --wheel-kinematics-file robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml`을 함께 추가한다. ICP가 설치된 환경에서는 `--lidar-icp`를 선택할 수 있다.

## 검증과 남은 인수

- USD 투영 대조 `run_20261216T164208570786Z_jeong_v2-map-attribution_700d98cd`. 수정 후 layout `run_20261216T164229180294Z_jeong_v2-map-layout_92ea4464` PASS. 레이저 및 안전 지도 모두 불일치 0/0. 선택 측정 그래프 생성은 matplotlib 미설치로 생략됐다.
- 최종 colcon `run_20261216T164559192311Z_jeong_v2-p0-p4-build_6d99ff61` 11 패키지 PASS. 변경 Python 구문 및 diff 검사 통과.
- Fake `run_20261216T164634079558Z_jeong_v2-fake-toolbox-cleanup_f9f9ea0a` 115.145 s wall. T001 toolbox_A 공급과 T002 CLEANUP 성공, 재고 2→1→2, 열린 인계 기록 없음, charge_A 복귀 확인. 기존 part_A·driver·waste 기록 `run_20261216T163140023993Z_jeong_v2-fake-supply-return_9b4d5a38`은 재실행하지 않았다.
- 원본 로그·설정·명령·종료 코드는 개발 PC의 `/home/eunjeong/pr112_recovery/evidence/` 아래 각 Run에 있다. GPU·실제 추론·파지·다중 PC·실시간 CCTV는 NOT TESTED.

## 최종 주행 인수

`6c3f990` 및 `8455d44`를 병합했다. #113 전용 회피, #117 전방 D455 인식, #119/#120 공통 RGB-D 감속을 포함한다. Drive Gate는 충돌 모니터 출력과 회피 허가를 검사한 뒤 보조 감속을 적용한다. 공구상자 직접 접근은 기존 배타 제어권을 사용한다. [주행 인계 명세](NAVIGATION_HANDOFF.md)

GPU A robot1에서 센서 주행과 전방 인식·보조 감속을 같이 확인하는 명령이다. 위 GPU A 환경을 먼저 설정한다. 주행 검출을 맡는 PC의 ROS Python에 Ultralytics와 PyTorch가 필요하다. YOLO11n 체크포인트는 팀 승인 파일을 사용한다. [모델 체크섬](robotics/repair_navigation_vision/models/README.md)

```bash
export REPAIR_NAV_VISION_WEIGHTS=/absolute/path/to/nav_yolo11n.pt
./run.sh system --robots 1 --domain 141 --headless --tray-profile pocket \
  --sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml \
  --wheel-kinematics-file robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml \
  --forward-vision --vision-slowdown
```

카메라 검출만 사용하려면 `--vision-slowdown`을 생략한다. 가중치는 환경 변수 또는 `--nav-vision-weights /absolute/path/to/nav_yolo11n.pt`로 주입한다. 센서 모드는 현장 장면에 맞는 보정 YAML 두 파일을 함께 사용한다. 전용 회피는 독립 robot1 센서 실행에서만 위 명령에 `--isolated-local-escape --isolated-escape-body-bounds="$VERIFIED_STOWED_BOUNDS"`를 추가한다. 값은 팔·적재물을 포함한 수납 외곽 `[xmin,ymin,xmax,ymax]`의 실측값(m)이며 허용 범위 밖이면 launch가 거부한다.

- 최종 빌드 및 관련 검사 `run_20261216T171420425596Z_jeong_v2-nav-merge_4268cbf9`. colcon 1회 12개 패키지 PASS, Drive Gate·감속·bringup 테스트 11개 PASS, 설치 launch 3종 및 신규 검출기 엔트리포인트 확인.
- 실행 래퍼 `run_20261216T171506587825Z_jeong_v2-nav-wrapper_64785e28`. 실제 설치 overlay 검사와 `run.sh system` 인자 전달 확인. OS 실행만 대체했다.
- 증거는 개발 PC의 `/home/eunjeong/pr112_recovery/evidence/v2-nav-{merge,wrapper}/`에 있다. Isaac, 모델 추론, 물리 제동·회피 및 현장 수납 외곽은 NOT TESTED.

## 조작·관제 후속

| 커밋 | 변경 파일과 완료 상태 |
|---|---|
| `6373253` | Isaac `bridges/{manipulator_bridge,skill_registry}.py`, `arm_link.py`, `toolbox_grasp/runtime.py`와 관제 `ops.py`, `scenario_fsm.py`, `clients.py`에서 A/B 선택 일괄 회수를 연결했다. 기존 정리대 좌표, 슬롯 안착·재파지 검사, 이웃 슬롯 보정, 예약 이동 및 Drive Gate를 사용한다. 배치 IK 후보 검색과 격리를 보강했다. `run.py`, `up.launch.py`, `pc_b.launch.py`에서 선택 옵션을 전달한다. |
| `f7178b1` | `capabilities.yaml`에서 미연결 실운영 흡착을 배정 전에 차단했다. `manipulator_bridge.py`가 거치 안 된 물체 상태를 실패 이유에 포함한다. `test_ops.py`에서 1회 운송·재고 반영과 두 번째 파지 실패 시 유효 적재 보존·격리를 확인했다. |
| `b2d5404` | #118 `8dbd672`의 [실험 폴더](experiments/vision_seg13_train/seg13_local_s_final_20261213_152047) 22개 파일과 [오프라인 스크립트](robotics/repair_vision/synthetic/cmp_wrist_offline.py)를 원본과 바이트 단위로 대조해 보존했다. |

최종 colcon 1회 12패키지 PASS (23.8 s, `run_20261216T182752637638Z_jeong_v2-manipulation-final_c760112d`). 같은 Run의 후속 diff 검사에서 #118 원본 CSV CRLF를 공백으로 보고했다. 원본 줄바꿈을 보존한 상태에서 diff 옵션을 조정해 재확인했다. 빌드 반복 없이 집중 검사 34개 및 `run.sh` 인자 확인 PASS (`run_20261216T182835298361Z_jeong_v2-manipulation-postbuild_dc24e60e`). 초기 Fake fixture에는 인계가 한 건만 등록됐고 두 건으로 수정한 후 통과했다. 증거와 명령은 개발 PC `/home/eunjeong/pr112_recovery/evidence/v2-manipulation-*/`에 있다.

### GPU A 시연 인수

위 GPU A 환경에서 승인된 `REPAIR_VISION_PYTHON` 및 `REPAIR_TOOLBOX_WEIGHTS`를 설정한다. 기존 단품 공급으로 A/B를 같은 작업대에 각각 인계한 후 등록된 두 상자를 회수한다.

```bash
export ROS_DOMAIN_ID=141
./run.sh system --robots 1 --domain 141 --headless --tray-profile pocket \
  --db-path /tmp/v2-pocket-cleanup-141.db --apply-demo-inventory --no-gui --no-web \
  --toolbox-supply-only --toolbox-direct-approach --toolbox-batch-cleanup
# 같은 도메인의 별도 터미널에서 한 작업이 끝난 뒤 다음 명령을 실행
./run.sh scenario toolbox_supply --item toolbox_A
./run.sh scenario toolbox_supply --item toolbox_B
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1
```

`--gui/--web`으로 화면을 선택할 수 있다. `--play-on-start/--no-play-on-start`는 Isaac 자동 Play를 선택한다. 기본 headless는 자동 Play를 유지한다. 일괄 회수 옵션을 생략하면 기존 요청형 단품 회수 경로를 사용한다.

### 다음 미완료 항목

- **P0 GPU BLOCKED** · 최신 Pocket의 두 상자 동시 적재와 정리대 양쪽 반환 경로, 이동 중 안착을 실측한다. 홈 걸림 시 원본 #111의 깊이 기반 기울기 분석·재삽입을 운영에서 쓰려면 인접 슬롯 적재가 있는 상태의 경로와 접촉을 먼저 확인한다. 현 실행은 기울어지거나 안착이 불확실한 경우 정지·격리한다. 한 장면에서 여러 검출 결과를 반환하는 인터페이스는 미연결이며, 각 파지 직전 해당 A/B 클래스를 다시 관측한다.
- **P1 GPU BLOCKED** · 안전 운반 자세에서의 팔·적재물 외곽과 배치 왕복 구간의 예약·정지 조건 측정이 필요하다. 차체 전진·복귀는 기존 수납·예약 경로 확인 전 활성화하지 않는다.
- **P2 GPU BLOCKED** · #67 흡착 독립 시퀀스의 선반 접근은 인접 L 상자를 3.2 cm 밀었고 S의 후방 트레이 적재는 TCP 미도달 기록이 있다. 최신 운영 정차점과 랙·작업대, 트레이 재흡착에 필요한 검증 자세와 경로가 확보된 뒤 PickPlace를 연결한다.
- **P3 부분 완료** · 불확실한 결과와 적재 중 취소를 격리하고 최근 실행기 load를 진단에 포함한다. 격리 후 자동 재파지·복귀는 보류. 조작 중단·복구의 실제 동작은 미검증.
- **판매대** · `retail.oil_grasp`는 기존 운영 PickPlace 액션의 클라이언트다. 모델 클래스 설정은 `repair_common/config/vision/models.yaml`에서 공유한다. 운영 판매대 공급은 `shelf_search_pick` 검증 전까지 차단하고, 전구박스의 집기 대상 프림과 모델 양성 캡처를 확인해야 한다. 주행·지도·CCTV·설비와 MoveIt 설정은 이번 변경 범위에 포함하지 않았다.
- 재개 시 `git fetch origin`과 `git log -5 --oneline origin/refactor/system-v2`로 이 표의 커밋을 대조한다. GPU가 확보되면 위 단일 로봇 A/B 회수 명령부터 수행한다.

## 교육장 인수 전 Headless 진행

- `f2cbb22` · `tools/system_v2/runtime_check.py`에 `--wait-ready` 추가. 초기 BLOCKED 응답 이후에도 지정 시간 안에서 READY를 기다린다. 단발 조회는 기존 동작을 유지한다.
- `bcc9f43` · `run_isaac.sh`에서 실행기와 Isaac 자식에 종료 신호를 전달할 전용 프로세스 그룹을 사용한다. CPU 회귀에서 생성자를 건너뛰는 손목 카메라 fixture에 신규 상태 필드를 추가했다.
- `c7e118c` · #67 흡착 시험에 공통 `--tray-profile pocket` 선택과 공통 Lula 정책 연결. 물리 실패 시 비정상 종료 코드를 반환한다.
- RTX 2060 12GB와 Isaac 5.1.0 사용. Pocket robot1 실제 수납과 손목 RGB-D `rgbd_captured` PASS (`run_20261216T230106227767Z_jeong_v2-headless-pocket_eface2bf`).
- 운영 센서 구성에서 READY, Drive Gate 조회, scan·IMU·휠/EKF·AMCL·전방 RGB/Depth/CameraInfo 발행을 확인했다. 예약 이동 요청 시 localization이 stale로 변해 안전하게 거절됐다 (`run_20261216T230442602084Z_jeong_v2-headless-nav_18092c09`). 후속 실행에서도 DDS 토픽 표시와 실제 메시지 수신이 일치하지 않아 주행 개시 조건을 통과하지 못했다. Nav2 도착은 미검증이다.
- `toolbox_AB_seg_best.pt`, `retail_3cls_seg_best.pt`, 팀 승인 `nav_yolo11n.pt`는 로컬 검색 결과 미확보. 모델 의존 파지·인식·보조 감속은 BLOCKED. 발견한 조립용 `assembly_yolo11n.pt`는 사용하지 않았다.
- 종료는 포그라운드 `run.sh` 또는 ROS launch에서 Ctrl+C를 사용한다. 다음 Isaac 실행 전에 `nvidia-smi`와 `pgrep -af '[r]un_sim.py|[s]uction_box_carry_test.py'`로 동일 세션 프로세스가 정리됐는지 확인한다. 분산 실행은 양 PC에서 도메인 141과 동일 로봇 목록을 사용한다.

### 교육장 실행과 판정

교육장 PC의 Isaac 경로와 가중치 위치를 확인해서 설정한다. 집 데스크탑에서 확인된 Isaac 경로는 `/home/eunjeong/isaacsim-5.1.0`이다. 분산 시 두 PC에서 공통 Fast DDS 프로파일을 사용하고 `ROS_AUTOMATIC_DISCOVERY_RANGE`를 localhost 전용으로 제한하지 않는다. 모델과 Python 환경은 해당 검출 노드를 실행하는 PC에 둔다.

```bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
export ROS_DOMAIN_ID=141
export ISAAC_DIR=/absolute/path/to/isaacsim-5.1.0
export REPAIR_VISION_PYTHON=/absolute/path/to/vision-venv/bin/python
export REPAIR_TOOLBOX_WEIGHTS=/absolute/path/to/toolbox_AB_seg_best.pt
export REPAIR_RETAIL_WEIGHTS=/absolute/path/to/retail_3cls_seg_best.pt
export REPAIR_NAV_VISION_WEIGHTS=/absolute/path/to/nav_yolo11n.pt
export SEG13_WEIGHTS=/absolute/path/to/seg13/best.pt
```

- **GPU A 단독** · 위 단일 로봇 A/B 명령에서 `--db-path`를 새 시험 DB로 지정한다. 다른 터미널에서 `./run.sh check --runtime --robots robot1 --timeout 120 --wait-ready`로 READY를 확인한다.
- **분산** · GPU A `./run.sh system --host gpu_a --robots 3 --domain 141 --headless --tray-profile pocket`. 관제 PC `./run.sh system --host control --robots 3 --domain 141 --tray-profile pocket --db-path /tmp/v2-control-141.db --apply-demo-inventory`. 필요한 공정 옵션은 해당 역할의 명령에 주입한다. [주행·전방 비전 설정](NAVIGATION_HANDOFF.md)
- **공구상자** · 위 공급 A·B 이후 CLEANUP. 실제 두 홈 안착·수납, 이동 중 적재 유지, 각 반환 후 ACK, 재고 복원 및 충전소 도착을 확인한다. 실패 시 `ros2 topic echo /robot1/arm_readiness --once`, `ros2 topic echo /robot1/runtime_preflight --once`, `ros2 service call /robot1/move_to_server/drive_ready std_srvs/srv/Trigger '{}'` 및 관제 작업 이벤트를 확인한다.
- **센서 주행** · 기존 센서 YAML 두 파일과 READY를 확인한 뒤 `ros2 run repair_control cli summon robot1 lift_1_wait`로 예약 이동을 요청한다. 접수 응답과 실제 도착은 `/control/status`에서 구분한다. 전방 감속은 승인 가중치와 RGB·Depth·CameraInfo·TF가 확인된 뒤 선택한다.
- **흡착 독립 시험** · `ISAAC="$ISAAC_DIR" OUT="$(mktemp -d)" timeout -s INT -k 20s 5m isaacpjt/repair_shop/suction/run.sh --headless --no-render --tray-profile pocket --box StockBox_1_1_1_L`. 선반 접근 수정이 필요한 진단 재현 경로이며, 부착·해제·안착과 이웃 물체 변위를 result.json에서 확인한다.
- **범퍼** · 승인 seg13 모델과 기존 협동 준비 조건을 확보한 뒤 통합 실행에 `--cooperative-transport`를 추가하고 `ros2 run repair_control cli request front_bumper --robots robot1,robot2`를 사용한다. 양측 파지, 수령 거치대 안착, 퇴각 ACK를 확인한다.
- **판매대** · 모델 확보 후 `./run.sh skill retail.oil_grasp --robot robot1`로 독립 Detect→PickPlace를 확인한다. 운영 판매대 공급과 전구박스는 현재 차단 상태다.
- 시험이 끝나면 Ctrl+C로 launch를 종료하고 Isaac 프로세스 정리 및 GPU 메모리 회수를 확인한다.

### 최종 실측 및 검증 기록

| 변경·검증 | 결과 |
|---|---|
| `c6e859f` · `unified_env.py`, `arm_link.py` | CPU 조립 검증의 고정 0.80 m 기준을 실제 USD 상판으로 교체했다. Pocket·stable에서 각각 4대의 URDF/관절 트리, LiDAR·D455, 제어 namespace·TCP·슬롯 정합성과 상판 0.450 m 확인. `run_20261216T230759347551Z_jeong_v2-final-assembly_0f27ff5e` PASS. |
| 지도·공통 에셋 | OpenUSD preflight PASS. 외부 driver/socket_wrench 에셋과 MDL 의존성은 보류. 레이저 및 안전 지도 차이 각각 0/0 (`run_20261216T230453825567Z_jeong_v2-final-layout_1e943b4e`). |
| `d175d50` · `run_sim.py` 물리 상태 기록 | 실제 Pocket 4대에서 sim 1.013 s에 `stowed=true`, `busy=false`, `load=empty`, 트레이 prim 위치 확인. RTX 2060 wall 40.496 s. `run_20261216T231232296365Z_jeong_v2-four-stow_ecd82453` PASS. |
| 흡착 `c7e118c`, `a99d7fd`, `6e33db6` · `suction_box_carry_test.py`, `suction/run.sh` | 최신 Pocket L 박스 시험은 sim 16.95 s에 SurfaceGripper 상태 1로 **FAIL**. 이웃 상자 0.039 m 변위. `run_20261216T230613097900Z_jeong_v2-suction-pocket_a30974e7`. 당시 Kit의 exit 0은 물리 결과와 달랐다. 래퍼 수정 후 mock 실측 실패/성공의 종료 1/0 확인 (`run_20261216T231506373214Z_jeong_v2-suction-exit_e69536cc`). 접근 자세 재검증 전 운영 연결 BLOCKED. |
| CPU, Fake, UI | 한 차례 colcon 12개 PASS. OpenUSD·단위 272개·Fake T001 공급/회수/DB SUCCESS (`run_20261216T230448420684Z_jeong_v2-final-postbuild_ec5398a7`). `8280386`에서 Pocket CLEANUP의 GUI/Web 표시 연결. WebSocket 2대 상태 및 Fake 차량 입고·리프트 상승/하강·차량 출고 ACK 통과 (`run_20261216T231356215470Z_jeong_v2-web-fake_95f9850d`). `7edd944` fixture 보완 후 launch·Drive Gate·GUI 집중 73개 통과. |
| GPU BLOCKED | 모델 기반 A/B 파지·운송, 판매대 파지, 협동 범퍼 및 전방 YOLO 감속. 실제 Nav2 도착은 freshness 및 DDS 메시지 수신 재현 확인이 필요하다. 집 PC에서 관측된 Fast DDS SHM 경고의 정확한 인과관계는 미확정이다. |

증거와 명령은 집 개발 PC `/home/eunjeong/pr112_recovery/evidence/`의 각 Run과 `scripts/`에 있다. 초기 OpenUSD/Pillow 경로, 테스트 fixture, WebSocket 기동 시점 실패 로그도 보존했다. GPU 재개 순서는 승인 모델 경로 확인 → 단일 로봇 풀 사이클 → A/B 일괄 회수 → 안전 조건이 확보된 기능 순이다.

## Pocket 운영 정리 및 #121 인수

| 항목 | 반영 상태 |
|---|---|
| Pocket·운영 재고 | `23015a3`, `eb26d3d`: Common 기본 Pocket 및 운영 CLI/launch Pocket 한정. 운영 재고에서 part_A, driver, wrench, socket_wrench 제외. 기존 SQLite 재고 행과 작업 기록은 보존하며 현재 카탈로그 품목만 관제에 전송. 구형 USD/맵을 함께 실행하는 launch override 거절(`ca5d342`). |
| #121 | 원본 `d051a11`의 retail_grasp와 실험 22 Run을 `1f663ac`에 이관. 원본 최종 배치 5/6. 3층(index 2) engine_oil 팔뚝 충돌, 전구박스 개구 폭 제한 유지. `488ebad`에서 공통 스킬 실행기의 측정 pose 기반 retail replay와 기존 tray depth fit 연결. 운영 PickPlace는 실측 도킹·정밀 관측·하역 계약 확보 전 차단. |
| #114·흡착 | 병행 브랜치의 `3669cd8`/ `5ce8482`/ `eabf683` 이관. 예약·Drive Gate를 사용하는 먼자리 접근/복귀와 SurfaceGripper PickPlace가 각각 승인된 프로파일을 읽는다. `mobile_approaches`, `suction_transfers`는 실측 자료가 없어 빈 상태다. |
| #111 | 이전 A/B 전용 슬롯·일괄 CLEANUP 유지. 원본 홈 걸림 복구는 인접 적재물과의 접촉·파지 경로 확인 전 자동 실행 보류. 한 프레임 다중 검출 미연결. |
| #116 | 교육장 자료 `99b4610`의 [28개 비교표](docs/training_handoff/PR116_PARKING.md)를 보존했다. 27개는 정적 스크리닝만 통과했고 leader는 안전 지도 18셀 및 USD 0.059 m 간섭. 대체 집결안도 도킹 스윕에서 예약 경계를 벗어나므로 위치 파일을 변경하지 않았다. |
| 주행 | 이전 왕복 증거는 `4c7f749` 기반의 미커밋 개선, GUI, lateral 보정 YAML과 scan refinement 사용. 이번 실행은 Pocket headless 및 현 운영 센서 프로파일. freshness를 유지하며 steady clock, source stamp/age와 Gate 이유 진단을 추가(`b2b6745`, `d6b6d64`). `--no-cctv`는 센서 분리 진단용(`bb7535b`). 이전 실험의 중복 MoveTo 프로세스를 정리했고 관제와 최종 cmd_vel 중복 가드 추가(`ca5d342`, `9959268`). |

공통 참조는 `assets.yaml`의 운영 USD, `robots.yaml` 및 `robots/{robot_instances,robot_models,trays}.yaml`의 로봇·Pocket, `locations.yaml`의 Nav2·스폰·관제·Skill 정차점, `shop*.yaml/pgm` 지도, `inventory.yaml`의 운영 목록, `vision/models.yaml`의 모델 클래스와 `manipulation/{skills,observation_profiles}.yaml`의 Skill 설정이다. 센서·휠 YAML은 위 GPU A 명령에서 같은 로봇·장면에 맞춘 두 파일을 함께 지정한다.

```bash
export ROS_DOMAIN_ID=141
export REPAIR_RETAIL_WEIGHTS=/absolute/path/to/retail_3cls_seg_v2_best.pt
./run.sh system --robots 1 --domain 141 --headless --no-cctv \
  --sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml \
  --wheel-kinematics-file robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml
# 같은 환경의 별도 터미널
./run.sh check --runtime --robots robot1 --timeout 120 --wait-ready --diagnostics
```

집 PC 확인에서는 유선 프로파일과 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`을 사용했다. 승인 모델 미확보로 #121 추론·PickPlace와 #111·#114·흡착 후속 물리 시험은 이번 범위에서 보류했다. CPU 집중 Run `run_20261216T233723593183Z_jeong_v2-pocket-intake_ae575965`에서 관제·DB 25개, 원본 retail 계산 15개, 흡착 상태 2개 PASS. 기존 272·73개, 스폰·지도 검사 재실행 없음.

### 도메인 141 센서 주행 결과

중복 서버 정리 후 `run_20261216T233942204137Z_jeong_v2-nav-current_d7a2a4bf`에서 robot1 `charge_A → lift_1_wait`를 실제 Isaac Headless로 실행했다. 관제 Summon 수락, Nav2 `Goal succeeded`, 관제 `lift_1_wait / WAITING` 확인. 최종 AMCL (4.3574, 1.2132) m, 명목 (4.30, 1.20) m와의 평면 차이 약 **5.9 cm**, 시작점 대비 직선 변위 **15.82 m**. 표본 318개, ROS 상태 도착 약 81.15 s wall. 실제 GT 오차와 yaw 오차는 이 측정에 포함되지 않았다. 설정은 DDS SUBNET, CCTV 비활성 단독 진단, 기존 센서·휠 보정과 안전 freshness였다.

`9959268`의 최종 속도 퍼블리셔 중복 차단은 CPU 집중 4개 검사에서 확인했다. 위 이동은 정리된 단일 서버에서 수행했다. `91ac303`은 retail replay 재파지 전 작업자 트레이 확인, `7b1437c`는 Pocket 기본 launch 및 운영 품목만 재고에 포함하는 회귀 조건을 반영했다. 관련 2개 검사 통과. 현장 후속은 승인 모델 설정 뒤 #121 실제 감지의 윗면 pose 계약, Nav2 도킹, 작업대 빈자리 확인이다. #111 홈 걸림 및 다중 관측, #114·흡착 승인 프로파일 작성과 GPU 검증은 남아 있다.
