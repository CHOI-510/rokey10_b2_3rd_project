# System V2 통합 체크포인트

| 항목 | 운영 상태 |
|---|---|
| #52 `1225d69` | Pocket 선택 시 robot1·2는 UR10e/2F-140과 공구 홈, robot3은 UR10e/4컵 흡착과 박스 홈을 사용한다. stable 롤백과 선택 robot4를 유지한다. |
| #106 `a575b28`, #109 `92b699e`, #110 `3ce1ad8` | 기존 정면 관측·공급 Skill과 직접 근접 접근 운영 경로 유지. 이번 변경의 실제 파지와 접근은 미검증. |
| #111 `97f50e5` | 0.45 m 정리대 장면 유지. 작업대 사선 관측과 기존 작업 종료 회수 외에 등록된 공구상자의 요청형 CLEANUP 연결. A/B 요청 클래스별 탐색 및 한 상자씩 반환. 다중 동시 적재와 홈 걸림 복구는 원본 독립 실행에 남아 있다. |
| #114 `c36e2c0` | 원본 깊이·빈자리 탐색 공유. 현재 정차 위치에서 상승·해제 pose IK를 검사하며 먼 후보는 실패 처리. 파지 중 허가된 베이스 접근과 복귀는 주행 제어권·안전 운반 자세 인수 후 연결한다. |
| #116 `2ad986f` | 28개 정차 좌표는 후보 유지. 측정 장면 `08f062f`의 USD와 운영 USD가 다르며 운영 좌표 변경 없음. |
| #118 `8dbd672` | seg13 실험 및 모델 설정 분리 유지. |
| 흡착 | 독립 실행의 부착 대상·해제 확인을 공유하며 운영 수납 인계에서도 Open 및 부착 목록 비어 있음을 요구한다. 운영 흡착 PickPlace는 작업 위치·경로 보정 인수 전까지 기존 가드 유지. MoveIt 보류. |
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
export ROS_DOMAIN_ID=218
./run.sh system --robots 1 --domain 218 --headless --tray-profile pocket --toolbox-supply-only --toolbox-direct-approach
```

같은 overlay와 도메인을 적용한 다른 터미널에서 공급 완료 뒤 회수를 요청한다. 빈 시연 DB에는 요청 전 `ros2 run repair_control cli inventory apply-demo`를 한 번 사용한다.

```bash
./run.sh check --runtime --robots robot1 --timeout 12
./run.sh scenario toolbox_supply --item toolbox_A
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1
```

- 독립 Skill은 [단독 플랜 생성 및 실행](experiments/pr112_followup/report.md#공통-skill로-정면-인식부터-pocket까지)의 `./run.sh standalone --live --headless --plan /tmp/toolbox-A-live.yaml --tray-profile pocket --domain 219`를 사용한다.
- 통합 3대는 `./run.sh system --robots 3 --domain 218 --headless --tray-profile pocket`. 선택 4대는 같은 명령에서 `--robots 4`.
- 분산은 GPU A에서 `./run.sh system --host gpu_a --robots 3 --domain 218 --headless --tray-profile pocket`, 관제 PC에서 `./run.sh system --host control --robots 3 --domain 218 --tray-profile pocket`. 공통 DDS 설정을 적용하고 localhost 전용 검색을 해제한다.
- 기본 기존 주행을 사용한다. robot1 센서 주행은 단일 로봇 system 명령에 `--sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml --wheel-kinematics-file robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml`을 함께 추가한다. ICP가 설치된 환경에서는 `--lidar-icp`를 선택할 수 있다.

## 검증과 남은 인수

- USD 투영 대조 `run_20261216T164208570786Z_jeong_v2-map-attribution_700d98cd`. 수정 후 layout `run_20261216T164229180294Z_jeong_v2-map-layout_92ea4464` PASS. 레이저 및 안전 지도 모두 불일치 0/0. 선택 측정 그래프 생성은 matplotlib 미설치로 생략됐다.
- 최종 colcon `run_20261216T164559192311Z_jeong_v2-p0-p4-build_6d99ff61` 11 패키지 PASS. 변경 Python 구문 및 diff 검사 통과.
- Fake `run_20261216T164634079558Z_jeong_v2-fake-toolbox-cleanup_f9f9ea0a` 115.145 s wall. T001 toolbox_A 공급과 T002 CLEANUP 성공, 재고 2→1→2, 열린 인계 기록 없음, charge_A 복귀 확인. 기존 part_A·driver·waste 기록 `run_20261216T163140023993Z_jeong_v2-fake-supply-return_9b4d5a38`은 재실행하지 않았다.
- 원본 로그·설정·명령·종료 코드는 개발 PC의 `/home/eunjeong/pr112_recovery/evidence/` 아래 각 Run에 있다. GPU·실제 추론·파지·다중 PC·실시간 CCTV는 NOT TESTED.
- `integration/v2-navigation`의 `6c3f990`에 `NAVIGATION_HANDOFF.md`가 없어 병합 보류. 인계 시 #113/#117/#119/#120과 bringup·공통 설정·Drive Gate 계약을 대조한다.
