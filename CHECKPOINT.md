# System V2 통합 체크포인트

| 항목 | 운영 상태 |
|---|---|
| #52 `1225d69` | Pocket 선택 시 robot1·2는 UR10e/2F-140과 공구 홈, robot3은 UR10e/4컵 흡착과 박스 홈을 사용한다. stable 롤백과 선택 robot4를 유지한다. |
| #106 `a575b28`, #109 `92b699e`, #110 `3ce1ad8` | 기존 정면 관측·공급 Skill과 직접 근접 접근 운영 경로 유지. 이번 변경의 실제 파지와 접근은 미검증. |
| #111 `97f50e5` | 0.45 m 정리대 장면 유지. 작업대 사선 관측 및 요청형 CLEANUP. 선택 옵션은 A/B를 새 관측으로 각각 확인한 뒤 두 전용 슬롯에 적재해 한 번에 운송한다. 슬롯 재파지 실패는 격리한다. 한 프레임 다중 검출과 홈 걸림 복구 이관은 남아 있다. |
| #114 `c36e2c0` | 원본 깊이·빈자리 탐색 공유. 현재 정차 위치에서 가까운 후보부터 최대 8개를 검사하며, 상승·해제 IK를 통과한 자리에만 배치한다. 검증 프로파일이 있을 때만 단일 로봇 접근·복귀 후보를 실행한다. 기본은 정차 배치다. |
| #116 `2ad986f` | 28개 정차 좌표는 후보 유지. 측정 장면 `08f062f`의 USD와 운영 USD가 다르며 운영 좌표 변경 없음. |
| #118 `8dbd672` | 원본 실험 기록 22개와 오프라인 손목 비교 스크립트 1개를 V2 경로에 보존했다. 모델 설정 분리 유지. |
| 흡착 | 독립 실행의 부착 대상·해제 확인을 공유하며 운영 수납 인계에서도 Open 및 부착 목록 비어 있음을 요구한다. 검증 프로파일용 흡착 PickPlace를 연결했고 기본 미보정 상태를 차단한다. 실운영 재고박스 요청은 배정·이동 전에 거절한다. MoveIt 보류. |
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
./run.sh check --runtime --robots robot1 --timeout 12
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
  --db-path /tmp/v2-pocket-cleanup.db --apply-demo-inventory --no-gui --no-web \
  --toolbox-supply-only --toolbox-direct-approach --toolbox-batch-cleanup
# 같은 도메인의 별도 터미널에서 한 작업이 끝난 뒤 다음 명령을 실행
./run.sh scenario toolbox_supply --item toolbox_A
./run.sh scenario toolbox_supply --item toolbox_B
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1
```

`--gui/--web`으로 화면을 선택할 수 있다. `--play-on-start/--no-play-on-start`는 Isaac 자동 Play를 선택한다. 기본 headless는 자동 Play를 유지한다. 일괄 회수 옵션을 생략하면 기존 요청형 단품 회수 경로를 사용한다.

### 다음 미완료 항목

- **P0 GPU BLOCKED** · 최신 Pocket의 두 상자 동시 적재와 정리대 양쪽 반환 경로, 이동 중 안착을 실측한다. 홈 걸림 시 원본 #111의 깊이 기반 기울기 분석·재삽입을 운영에서 쓰려면 인접 슬롯 적재가 있는 상태의 경로와 접촉을 먼저 확인한다. 현 실행은 기울어지거나 안착이 불확실한 경우 정지·격리한다. 한 장면에서 여러 검출 결과를 반환하는 인터페이스는 미연결이며, 각 파지 직전 해당 A/B 클래스를 다시 관측한다.
- **P1 GPU BLOCKED** · 안전 운반 자세에서의 팔·적재물 외곽과 배치 왕복 구간의 예약·정지 조건 측정이 필요하다. 현장 프로파일에 한해 연결된 차체 전진·복귀는 실측 전 활성화하지 않는다.
- **P2 GPU BLOCKED** · #67 흡착 독립 시퀀스의 선반 접근은 인접 L 상자를 3.2 cm 밀었고 S의 후방 트레이 적재는 TCP 미도달 기록이 있다. 최신 운영 정차점과 랙·작업대, 트레이 재흡착에 필요한 검증 자세와 경로가 확보된 뒤 연결된 PickPlace 후보를 현장에서 검증한다.
- **P3 부분 완료** · 불확실한 결과와 적재 중 취소를 격리하고 최근 실행기 load를 진단에 포함한다. 격리 후 자동 재파지·복귀는 보류. 조작 중단·복구의 실제 동작은 미검증.
- **판매대** · `retail.oil_grasp`는 기존 운영 PickPlace 액션의 클라이언트다. 모델 클래스 설정은 `repair_common/config/vision/models.yaml`에서 공유한다. 운영 판매대 공급은 `shelf_search_pick` 검증 전까지 차단하고, 전구박스의 집기 대상 프림과 모델 양성 캡처를 확인해야 한다. 주행·지도·CCTV·설비와 MoveIt 설정은 이번 변경 범위에 포함하지 않았다.
- 재개 시 `git fetch origin`과 `git log -5 --oneline origin/refactor/system-v2`로 이 표의 커밋을 대조한다. GPU가 확보되면 위 단일 로봇 A/B 회수 명령부터 수행한다.


## 교육장 최종 검증 브랜치

- 원격 기준 main `d8e6d561e1732dd81bb092795f41484d3201cc11`, Draft #112 `a4ac9fe682d95509de73efa12af96c95ce40d5c9`. `b2d5404..a4ac9fe`에는 데스크탑 체크포인트 변경만 있다. 기존 기능을 재작성하지 않고 확정된 후속 파일만 옮겼다. 기존 브랜치에 쓰지 않았다.
- worktree `/tmp/v2-operations-final`, 브랜치 `integration/v2-operations-a4ac9fe`. `586fd93` GUI/Web CLEANUP 진입 및 실제 Pick의 attach·순간이동 차단. `f7370a5` #114 원거리 배치의 선택적 예약·접근·복귀. `d504595` 실측 프로파일용 흡착 PickPlace와 공유 SurfaceGripper ACK. `ddaf7ab` 작업대 이동 중 Drive Gate 모드·신선도와 전방 RGB 공통 경로 검사.
- 이미 완료한 CPU 검증은 A/B 2건 공급 후 묶음 CLEANUP Fake `59df6559` PASS(재고 아이템별 2→1→2), 관제 26개 `b44e8916`, 흡착 22개 `700f023f`, 주행·bringup 76개 `d6b4559f` PASS다. 최종 a4ac9fe 기반 빌드 `8a0c6366`은 시작했다.
- **BLOCKED** · 홈 걸림 자동 재삽입, 한 프레임 A/B 다중 검출, 원거리 배치와 흡착의 현장 물리 완료. 미보정 프로파일은 기본 빈 값이다. 정차점이나 외곽을 시험 숫자로 채우지 않았다.
- 다음 실행 | `cd /tmp/v2-operations-final; git status --short --branch; git log -5 --oneline`. 빌드 `8a0c6366` 완료 후 `REPAIR_BUILD_DIR=/tmp/v2-operations-build bash tools/training_handoff/verify_candidate.sh`. 이어서 인수 문서와 후보 커밋을 확인한다. GPU A는 도메인 141을 사용한다.
- `8a0c6366` 최종 후보 colcon 12개 패키지 PASS, 80.797 s(벽시계). 빌드 폴더 `/tmp/v2-operations-build`. GPU A 도메인 141로 CHECKPOINT와 인수 명령을 통일했다. 마지막 CPU 명령은 `REPAIR_BUILD_DIR=/tmp/v2-operations-build bash tools/training_handoff/verify_candidate.sh`다.
- 최종 CPU `c789d7c0` PASS. 주행·bringup·트레이 116개와 관제·공통·DB·흡착·모델 264개로 총 380개. 33개 YAML, import·컴파일, USD/해시 preflight와 1~4대·분산·센서 launch 확인. rosdep의 `ament_python` 키와 CPU 호스트의 `ros-jazzy-rtabmap-odom`은 미해결이다.
- 최종 설치본 Fake `131d785b` PASS. T001/T002 공급, T003 묶음 회수, 각 A/B 2→1→2, 벽시계 79.988 s. 운영 동작·리소스 추적은 [기능·PR 비교](docs/training_handoff/FEATURES.md), [GPU A 인수](docs/training_handoff/GPU_A.md), [검증](docs/training_handoff/VALIDATION.md)에 있다.
- 채택 보류 | PR #116 대체 집결 쌍은 지도·회전 스크리닝을 통과했으나 명목 최종 도킹 스윕이 예약 경계와 안전 지도에 걸린다. 실측 없이 위치·모델·기구값을 채택하지 않는다.
- 재개 명령 | `git log -6 --oneline`과 `git status --short --branch`로 후보를 확인한다. GPU A는 도메인 141에서 기존 설정으로 단품을 먼저 확인하고, 물리 검증이 완료되면 묶음·원거리·흡착 순으로 진행한다.
