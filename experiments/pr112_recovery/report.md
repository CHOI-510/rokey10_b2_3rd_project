# PR #112 회귀 복구 및 시연 인수 기록

기준 main은 `d8e6d561e1732dd81bb092795f41484d3201cc11`, 수정 전 PR은 `f87a95059f10dfbc025fcb1fc7884af79fc348be`다. GPU는 RTX 2060 12 GiB, 드라이버 580.196.07, Isaac Sim 5.1.0, ROS 2 Jazzy를 사용했다. 기본 관제는 reservations + Nav2다.

| 기능 | main 상태 | 수정 전 #112 상태 | 수정 내용 | 수정 후 실제 테스트 결과 |
|---|---|---|---|---|
| LiDAR, ROS 2 OmniGraph, TF | 원본 robot1 그래프에 Clock, OdomTopic, LaserTF, RTX Scan, Command, Actuation 존재 | 원본 USD 그래프의 namespace 및 입력 관계는 main과 일치. 단독 팔 시험이 ROS 그래프를 비활성화한 뒤 PhysX LiDAR 생성 시도 | 단독 팔 계획에서 주행 로봇 목록을 비우고 운영 경로의 LiDAR mount와 LaserTF 검사는 유지 | 운영 PhysX 360빔 scan, clock, odom 및 Nav2를 실제 확인. 3대의 LaserTF, odometry 및 차체 actuation 대상은 파생 USD로 확인 |
| AMCL, Nav2, 관제 배정 | 충전소 초기 자세를 설정해 AMCL 및 Nav2 실행 | 정차 중 AMCL pose 발행 간격 때문에 Preflight `BLOCKED localization`. MoveTo는 상태 확인 필요 | 유효한 scan이 들어올 때 AMCL 자체 `request_nomotion_update` 호출. 기존 유효성·covariance·freshness·Drive Gate 조건 유지 | GT robot1의 Preflight `READY` 연속 8회, Nav2 active, MoveTo SUCCEEDED. 정차 오차 0.040 m, 0.021 rad. 3대 Preflight READY 및 팔 수납 |
| #52 하드웨어 | 원본 #52 pocket 에셋과 별도 흡착 운반 시험 존재 | Pocket은 선택 기능. 운영 조립은 robot3에 흡착 형상만 장착 | 시연 CLI에 3대 Pocket 기본 적용. 양쪽 D455와 기존 4컵 SurfaceGripper D6 조립 연결 | 3대 Isaac 조립 및 수납 PASS. robot1·2 2F-140, robot3 4컵 D6. 트레이 원본은 #52 최종 커밋과 바이트 동일 |
| 센서 기반 주행 | wheel, IMU, wheel odom, EKF와 선택 ICP 경로 제공 | `up.launch.py`에서 보정 wheel 파일을 전달하지 않아 빈 행렬이 기본 선택 | 명시적 Isaac·ROS 보정 YAML 전달 및 선택 ICP 플래그 | robot1 wheel states, IMU, wheel odom, EKF, scan 모두 실측. Preflight READY, Nav2 active, MoveTo SUCCEEDED. 정차 오차 0.014 m, -0.003 rad. ICP는 패키지 부재로 NOT TESTED |
| 공구상자 공급·회수 | #106 독립 RGB-D → 인식 → 메카넘 접근 → 정밀 인식·파지 → 트레이 경로. main 관제는 예약 접근 | #106 정면 촬영은 사용자 GPU에서 PASS. 추론 Python 경로 누락. 단독 메카넘과 관제 예약 접근의 공통 제어권 전환은 미연결 | 비전 Python 및 모델 경로를 CLI 또는 환경변수에서 읽고 시작 전에 검사. 관제의 예약 → 파지·적재 → 수납 → 작업대 이동·재파지 → 배치 흐름 유지 | 모델 미확보 조기 실패를 확인. 설치 Python의 Ultralytics 8.4.238 사용 가능. 확인한 로컬 모델 4개에 toolbox_A/B 세그멘테이션 클래스 없음. 공급·회수 물리 사이클은 NOT TESTED |
| 리프트·차량·범퍼·GUI·Web·SQLite | 기존 설비 브리지, 협동 실행기, 앱 및 상태 갱신 경로. 지게차는 #64에서 제거 | 파일 재배치 후 기존 실행 경로 확인 | 설정과 호출 경로 비교 | 브리지·관제 기동 및 단위 테스트 270건 PASS. 설비 동작, 범퍼 협동, GUI·Web 시연은 NOT TESTED |

## 회귀 원인과 검증 범위

- 원본 그래프에서 `/World/robot1/chassis_link/RtxLidar`와 `/World/Robot1ROS2/LaserTF`를 확인했다. PhysX 파생 USD는 중복 발행을 막기 위해 기존 RTX `Scan`과 `LidarRender`를 제거하고, 고정 레이저 TF와 주행 그래프를 보존한다. 복제본은 robotN으로 대상 경로와 namespace를 바꾸고 전역 clock 발행은 robot1에 둔다.
- Build 후 Jazzy overlay에서 GT와 센서 모드를 별개로 실행했다. AMCL 초기 pose는 `charge_A`의 (-8.5 m, -8.0 m, 1.571 rad)를 사용했다. 정차 중 실측한 센서 및 AMCL pose 표본은 Run 로그에 있다. `MoveTo`의 첫 임시 목표 (-15.5 m, -6.8 m)는 충돌 지도상의 lethal cell로 ABORTED였으며 이후 현재 충전소 근처의 (-8.5 m, -7.1 m, 1.571 rad)로 시험했다.
- 수정 전 headless 세션은 초기화가 끝난 뒤 clock과 scan을 발행했다. 시연 CLI는 headless에서 `--play-on-start`를 명시적으로 전달한다. 기존 안전 조건은 정지, 데이터 단절, 유효하지 않은 AMCL pose에서 계속 배정을 차단한다.
- #106의 직접 메카넘은 단독 실행에서만 바퀴를 독점한다. 관제는 예약 접근을 사용한다. 새 제어권 전환을 추가하지 않았으며 전 과정 물리 인수는 해당 모델과 제어권 전환 검증이 필요하다.
- 운영 PickPlace의 `suction_grasp_not_implemented`는 main에도 있다. 독립 안정 트레이 시험은 5 kg 박스 부착 14.17 sim s, 들어 올리기 완료 16.43 sim s, 해제 42.96 sim s, 로봇 트레이 안착 43.97 sim s를 확인했다. 선반 옆 박스가 2 cm 이상 움직였고, 복도 진입 뒤 `go_east`에서 180 wall s 제한에 도달했다. 작업자 트레이 재파지·배치는 NOT TESTED다.
- 동일한 GT·PhysX·robot1·stable·no-render 조건에서 main과 수정 후 브랜치 모두 clock, odom 및 360빔 scan의 전진 stamp를 각각 3개씩 수신했다. 이 비교의 초기 수신기는 `tf_static`을 volatile QoS로 구독해 정적 TF 표본을 잡지 못했고 두 Run은 종료 코드 1을 유지한다. 정적 TF 관계는 OpenUSD 비교에서 검증했고 실제 `map → odom → base_link`는 운영 Nav2 활성화와 목적지 도달로 확인했다.
- Layout, 전체 단위 검사 1회 및 Python 구문 검사 통과. 현장 장비, 조합별 물체 마찰 실측, 장거리 주행, 실패율, 센서 Hz, RTX scan과 ICP의 물리 데이터는 N/A 또는 NOT TESTED.

## 로봇 및 원본 에셋

| 로봇 | 그리퍼·TCP | Pocket | 충돌 prim |
|---|---|---|---|
| robot1 | UR10e + Robotiq 2F-140, `/World/robot1/gripper_center` | `pedestal_gripper.usda`, toolbox_A, toolbox_B, spare | 29 |
| robot2 | UR10e + Robotiq 2F-140, `/World/robot2/gripper_center` | `pedestal_gripper.usda`, toolbox_A, toolbox_B, spare | 29 |
| robot3 | UR10e + 4컵 SurfaceGripper, `/World/robot3/ur_tool0/suction_center` (tool0 +z 0.137 m), 투핑거 joint 비활성 | `pedestal_suction.usda`, boxes | 5 |

원본 파일 위치는 `isaacpjt/assets/robots/mobile_manipulator/tray/`다. SHA-256은 gripper `29154d26ba981d163bdcdf15ed24d40fe4fea121d42a7b93815e173dfdc900d5`, suction `699c160c6c5b26f8bbd4dae63b1a0520cdb098c53931be732dbb6a1b6f07ef1f`다. 두 값 모두 #52 최종 `1225d69`와 일치한다. #52 재질의 정지 마찰 2.0, 동마찰 1.8은 USD 설정값이다. 정적 [팔 마운트·TCP 좌표](assembled-geometry.json)는 저작된 USD 변환의 차체 기준 m이다. 수납 중 TCP 실측은 N/A다. 세션에서 마찰 재질 상속, 로봇별 전방·손목 D455 카메라 prim 8개, robot3의 D6 관절 4개를 확인했다. [조립 수치](hardware-metrics.json)에서 확인할 수 있다.

| 로봇 | Isaac 렌더 사진 | 트레이 상부 |
|---|---|---|
| robot1 | [로봇](photos/robot1-robot.png) | [홈](photos/robot1-tray.png) |
| robot2 | [로봇](photos/robot2-robot.png) | [홈](photos/robot2-tray.png) |
| robot3 | [로봇](photos/robot3-robot.png) | [홈](photos/robot3-tray.png) |

## 재현

Jazzy가 설치된 PC에서 저장소 루트를 사용한다. 빌드는 한 번 수행한다. 팀 시연 도메인 대신 미사용 로컬 도메인을 사용한다. GPU 로딩과 세션이 겹치지 않도록 각각 종료한 뒤 다음 명령을 실행한다.

```bash
./run.sh build --executor sequential
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
export ISAAC_DIR="$HOME/isaacsim-5.1.0"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=218
timeout -s INT -k 20s 6m ./run.sh system --robots 3 --domain "$ROS_DOMAIN_ID" --headless --tray-profile pocket
```

별도 터미널에서 같은 도메인과 ROS 환경을 사용한다. 짧은 MoveTo는 새 robot1 단독 초기 위치에서 실행한다.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=218
./run.sh check --runtime --robots robot1,robot2,robot3 --timeout 12
ros2 action send_goal /robot1/move_to repair_interfaces/action/MoveTo '{x: -8.5, y: -7.1, yaw: 1.571}'
```

센서 시험은 기존 robot1 보정 파일을 함께 지정한다. `--lidar-icp`는 `rtabmap_odom` 설치 후 선택한다.

```bash
timeout -s INT -k 20s 5m ./run.sh system --robots 1 --domain 221 --headless --tray-profile pocket \
  --sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml \
  --wheel-kinematics-file robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml
```

공구상자 독립 시험은 해당 모델 확보 후 [#106 공정 실행 절차](../../docs/refactor_v2/TOOLBOX_STAGE_CHECK.md)를 사용한다. 이 PC에서 확인한 비전 Python은 `/home/eunjeong/pr51_vision_venv/bin/python`이다.

## 증거 및 남은 조건

`runs/`에 Run ID, 메타데이터 및 명령을 기록했다. 주요 Run과 관측 결과는 아래와 같다.

| 검증 | 증거 Run | 결과 |
|---|---|---|
| 원본 그래프 대조 | `run_20261216T100629980882Z_jeong_pr112-graph-compare_dde7bede` | main / #112 입력 관계 동일 |
| robot1 GT / Preflight / MoveTo | `run_20261216T100221230028Z_jeong_pr112-phase-b-tmpfs_0f7da4ad` | 실제 PASS |
| 3대 pocket 및 독립 네임스페이스 | `run_20261216T100817788478Z_jeong_pr112-phase-c-physics_0a83c256` | 3대 수납 및 READY. robot1은 최초 lifecycle 조회에서 inactive였고 뒤이어 launch 로그에서 세 로봇의 navigation 활성화 확인 |
| PhysX 파생 USD | `run_20261216T101015023284Z_jeong_pr112-assembled-physx_5de9774d` | OpenUSD PASS |
| robot1 센서 주행 | `run_20261216T101003818143Z_jeong_pr112-sensor_14285b82` | 실제 PASS |
| 독립 흡착 박스 | `run_20261216T101818033722Z_jeong_pr112-suction-carry_d9d810b8` | 실제 흡착·들기·해제·안착 확인. 주행 중 180 wall s 제한, 종료 124 |
| 최종 하드웨어 및 6장 렌더 | `run_20261216T101731369567Z_jeong_pr112-hardware-evidence_88220fe4` | 실제 PASS. 촬영만 추가한 테스트용 diff 포함 |
| 빌드 및 단위 테스트 | Jazzy colcon 11개, `run_20261216T101231495557Z_jeong_pr112-unit-final_f0be9aa3` | 단위 270건 PASS |
| 공구상자 모델 진단 | `run_20261216T101310631286Z_jeong_pr112-toolbox-model_1295e220` | 모델 누락 메시지 및 종료 코드 2. 공정은 NOT TESTED |

그래프 비교, 파생 USD 검사 및 최소 ROS 2 수신 검사는 `reproduction/`에 있다. GPU 로그의 샘플링 간격은 약 1초 wall time이고, 센서·AMCL stamp는 Isaac simulation time이다. 성공 Run의 정차 값은 MoveTo 최종 1.0 sim s 유지 조건의 출력이다. 샘플 수와 채널은 Run 로그에 기록했다.

원본 로그와 빌드 기록은 개발 PC의 `/home/eunjeong/pr112_recovery/evidence/` 및 독립 worktree의 `.v2-build/log/`에 있다. 원본 로그 묶음 `initial-runs.tar.gz`와 `gpu-and-validation-runs.tar.gz`는 `tar -tzf`로 목록을 확인한다. 무결성 정보는 같은 폴더의 `SHA256SUMS`에 있다. 홈 디스크 ENOSPC로 실패한 Run과 초기 촬영 진단은 성공 Run과 함께 보존했다. 별도 배포본이 필요한 경우 이 PC에서 압축 파일을 전달받아야 한다.

병합 판단은 CONDITIONAL. 공구상자 모델 확보, 실제 공급·회수 검증, 운영의 직접 메카넘 제어권 전환, 흡착 운영 PickPlace 및 멀티 PC·설비 운용 인수가 남았다.
