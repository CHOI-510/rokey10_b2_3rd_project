# #40 최종 차체 트레이 운반

robot1은 공구정리대 스패너 `wrench`, robot2는 부품창고 `drill`이다. 물리 PICK → 자기 트레이 안착 확인 → 주행 → 트레이 재파지 → 목적지 물리 PLACE → 관제 완료 순서로 확인한다. `COBOT3_FRONT_ARM_USD`와 `COBOT3_SEG13_ASSET`을 설정하고 각 시험에 새 출력 디렉터리와 DB를 사용한다.

    RUN=$(mktemp -d /tmp/pr40-tray.XXXXXX)
    python3 isaacpjt/repair_shop/validation/pr40_config.py "$RUN/ros-config"
    export REPAIR_CONFIG_DIR="$RUN/ros-config"
    SPAWN=robot1,robot2
    ROBOTS=robot1,robot2
    isaacpjt/repair_shop/run_isaac.sh --robots "$SPAWN" --navigation-robots "$ROBOTS" --grasp-mode physics \
      --pr40-config isaacpjt/repair_shop/validation/pr40.yaml --pr40-output "$RUN/grasp" \
      --physics-lidar --play-on-start

같은 `RUN`, `ROBOTS`, DDS 환경을 사용한 별도 ROS 터미널에서 실행한다.

    ros2 launch repair_bringup pc_a.launch.py robots:="$ROBOTS" fake_manip:=false
    ros2 launch repair_bringup pc_b.launch.py robots:="$ROBOTS" move_backend:=reservations db_path:="$RUN/control.db"
    ros2 launch repair_bringup pc_c.launch.py use_fake:=true
    ros2 run repair_control cli request wrench --workplace lift_1 --robots robot1
    ros2 run repair_control cli request drill --workplace lift_2 --robots robot2

GPU는 **스패너 단독 → 드릴 단독 → 두 대 동시** 순서로 진행한다. 첫 시험은 `SPAWN=robot1`과 `ROBOTS=robot1`, 두 번째는 `SPAWN=robot1,robot2`와 `ROBOTS=robot2`를 사용한다. 두 대 시험에서 로봇별 결과와 `[pr40_grasp]` 실행 구간 중첩을 기록한다. PhysX 파지·차체 트레이 주행·재파지는 GPU 미검증이다. [시험 절차](isaacpjt/repair_shop/validation/README.md)

CPU/Fake 133개 통과. [실험 기록](experiments/issue_040_dual_tray/run_20261214T045829554689Z_jeong-xps_issue_040_dual_tray_056cecb2/report.md).

---

# #35 단일 로봇 스패너 물리 파지

`--grasp-mode physics`로 같은 Isaac 장면·팔을 사용한다. 기본값은 `attach`이고 standalone 실행은 그대로다. 물리 PICK은 `wrench`를 차체 트레이에 싣고, PLACE는 이동 후 같은 prim을 다시 집어 `tray` 또는 `rack`에 놓는다. 장면 초기 배치는 `isaacpjt/repair_shop/sim_config.yaml`의 `physical_grasp`에서 조정한다.

CPU에서 bringup 24개와 관제 등 단위 107개 통과. [성공 Run](experiments/issue_035_physical_grasp/run_20261214T043211766245Z_jeong-xps_issue_035_physical_grasp_0a9926a5/report.md), [초기 경로 설정 실패 Run](experiments/issue_035_physical_grasp/run_20261214T043143814585Z_jeong-xps_issue_035_physical_grasp_fd7b7c78/report.md). CPU 대역으로 attach 회귀 및 물리 모드 왕복·실패·취소를 확인했다.

GPU PC에서 Isaac과 ROS 터미널의 DDS 설정을 맞춘 뒤 실행한다.

```bash
isaacpjt/repair_shop/run_isaac.sh --robots robot1 --grasp-mode physics --physics-lidar --play-on-start
# ROS 환경을 source한 터미널에서 각각 실행
ros2 launch repair_bringup pc_a.launch.py robots:=robot1 fake_manip:=false
ros2 launch repair_bringup pc_b.launch.py robots:=robot1
ros2 run repair_control cli request wrench --workplace lift_1 --robots robot1
```

첫 GPU E2E는 GUI 또는 위 요청 → 공구 보관소 주행 → 물리 PICK 및 차체 트레이 안착 → lift_1 운반 → 같은 스패너를 물리 PLACE → 관제 결과 확인 순서다. 양쪽 좌표·IK·충돌 여유, 실제 마찰 파지와 주행 중 안착, 취소 시 접힘과 물체 위치는 GPU에서 확인해야 한다.

---

# PR #30 주행 안정화 인수인계

## 브랜치 / 기반

- 작업 브랜치: `fix/pr30-navigation-stabilization`
- 분기 기반: `origin/feat-27-dual-navigation` @ `556c36b`
- `git fetch origin` 완료. 다만 GitHub API 연결 오류로 PR #30의 실제 head/ref를 조회하지 못했다. PR #30과 이 기반 커밋의 동일성은 미확인이다.
- 원격에는 push하지 않았다. P0 변경만 로컬 커밋했다.

## P0 결과

- 다섯 wait가 목적지와 같은 좌표였던 문제를 수정했다. 목적지 중심에서 1.74–2.77m 떨어진 임시 후보를 사용한다.
- lift_1/2 park를 각 트레이에서 2.36–2.68m 떨어지도록 옮겼다. 같은 lift의 park 간 중심 거리는 2.6m/3.5m다.
- 좌표는 `shop.yaml`의 맵 원점/해상도와 점유 이미지로 검토했다. 후보 지점의 회전 1.2m×1.0m footprint를 0.025m 간격으로 검사했으며, 9개 pose 각각 1,927개 표본에서 점유/미지/맵 밖이 0이었다. 이는 정적 래스터 검사이며 현장 좌표, 전체 경로, 동적 충돌 안전성을 증명하지 않는다. 새 좌표는 모두 임시다.
- config 검사에서 모든 장소 중심 간격 1.2m 이상, wait-목적지 간격 1.5m 이상, park-트레이 간격 1.2m 이상, wait 중심이 장비 잠금 사각형 밖인지 검사한다. 중심 거리 검사는 동적 충돌 검증이 아니다.
- `pc_a_integration.launch.py`에서 `encounter_yield`와 `encounter_safety_verified`를 false로 바꿨다. 양보 coordinator는 정확히 2대로 제한되어 있으며 4대에서는 활성화하지 않는다.
- RMF 예약/양보 취소 및 경로 복귀의 물리 연동은 GPU 환경에서 확인하지 않았다.

## 실험 및 검증

- `run_20261212T140543940627Z_jeong-xps_issue_022_nav_handoff_2bdc1355`: 변경 전 실패 증거. `stock`과 `stock_wait`가 0m로 동일함을 확인. 104 passed, 1 failed.
- `run_20261212T140721736838Z_jeong-xps_issue_022_nav_handoff_3035d656`: 변경 후 `./test.sh` 105 passed. Navigation 전체 수집은 설치된 ROS에 `geometry_msgs` Python 모듈이 없어 중단됨.
- `run_20261212T140757445412Z_jeong-xps_issue_022_nav_handoff_8b4d02e5`: 이전 시도는 테스트 셸에서 workspace overlay를 source하지 않았다. 당시 `repair_control` 탐색 실패를 미빌드로 단정한 기록은 부정확했다.
- `run_20261212T140843436160Z_jeong-xps_issue_022_nav_handoff_85732811`: ROS Jazzy를 source해도 `geometry_msgs`가 설치되어 있지 않아 navigation 전체 테스트 수집 불가.
- `run_20261212T140930544534Z_jeong-xps_issue_022_nav_handoff_d6c7d11e`: `./test.sh` 105 passed, encounter geometry 6 passed.
- `run_20261212T141123316913Z_jeong-xps_issue_022_nav_handoff_1ce5128b`: wait/park 9개, 각 1,927개 footprint 표본에서 occupied/unknown/out-of-map 모두 0. 정적 점유 지도 검사이며 물리 안전 증거는 아니다.
- `run_20261212T141423333904Z_jeong-xps_issue_022_nav_handoff_a631e8da`: lift_1 wait 후보 430/1,927 표본이 occupied로 실패. 실패 설정과 로그 보존.
- `run_20261212T141513767563Z_jeong-xps_issue_022_nav_handoff_6b252f83`: wait 후보 수정 후 정적 footprint map 검사 통과.
- `run_20261212T141528430681Z_jeong-xps_issue_022_nav_handoff_9c098218`: 최종 `./test.sh` 106 passed, encounter geometry 6 passed, footprint 검사 통과.
- `run_20261212T144134432074Z_jeong-xps_issue_022_nav_handoff_a87686e6`: ROS 및 overlay를 같은 셸에서 source하고 domain 156 localhost smoke. 단위 106 passed; smoke는 `~/.ros/log` 쓰기 권한 오류로 실패.
- `run_20261212T144232748054Z_jeong-xps_issue_022_nav_handoff_562ea36d`: ROS 로그 경로를 `/tmp`로 옮겼지만 임시 Fast DDS XML의 protocol 값 오류와 sandbox socket 제한으로 실패.
- `run_20261212T144727639574Z_jeong-xps_issue_022_nav_handoff_d845f457`: 전체 12개 package `colcon build --symlink-install` 성공, `repair_control/navigation/bringup` prefix 확인.
- `run_20261212T144414268533Z_jeong-xps_issue_022_nav_handoff_ea6ff757`: 재빌드 후 XML 없이 localhost-only로 분리하고 socket 권한을 받아 재검증. `./test.sh --smoke` 성공: unit 106 passed, fake 시나리오 `SUCCESS`, wall 152.822s. 물리/시뮬레이션 성공을 뜻하지 않는다.
- Run 폴더는 `experiments/issue_022_nav_handoff/`에 보존했다. 모든 Run은 CPU/mock/static이며 Isaac Sim/실물 물리 시험이 아니다.

## GPU_VALIDATION_PENDING

GPU PC에서 아래 순서로 확인한다. DDS 팀 파일을 수정하지 말고 기존 독립 domain/localhost 격리를 유지한다.

```bash
ROS_DOMAIN_ID=138 isaacpjt/repair_shop/run_isaac.sh --headless --robots robot1,robot2 --physics-lidar
ROS_DOMAIN_ID=138 ros2 launch repair_bringup pc_a_integration.launch.py fake_manip:=true
ROS_DOMAIN_ID=138 ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2 fake_manip:=true encounter_yield:=true encounter_safety_verified:=true
```

1. 두 로봇 서로 다른 목적지 동시 주행 및 동일 목적지 예약/대기, 예약 해제 뒤 후속 이동.
2. 교차 경로에서 양보 기능은 `encounter_yield:=true encounter_safety_verified:=true`를 명시적으로 줘서 별도 시험한다. 이 설정은 안전 승인 표식이며 이번 작업에서 검증 완료가 아니다. 장애물/scan 단절 정지, 취소·재개, 경로 이탈, MoveTo 완료 통보를 확인한다.
3. 종료 오차, 벽시계 소요시간, 최소 로봇 간 거리, 장애물 clearance를 단위와 샘플링 방법을 기록해 측정한다.
4. 새 wait/park 후보의 경로 접근성과 회전 footprint를 맵/장면에서 검토하고 필요하면 실제 담당자가 좌표를 확정한다.

현재 GPU 노트북에서 Isaac Sim을 실행하지 않았다. 로봇 footprint 안전, 정차오차, 센서 단절 정지, 실제 양보의 안전성은 미검증이다.

## 후속 범위

- P1 IMU, wheel_states, wheel odometry, sensor EKF 및 비교 도구: P0 handoff 시점에는 미착수. 진행 내용은 센서 브랜치의 이 문서 하단 참조.
- P2 4대 구성 확장 및 GPU 시험 수집 자동화: 미착수. 자동 양보 4대 확장은 제외.
- 센서 작업은 아래 별도 `feat-sensor-odom` 브랜치에서 이어간다.

## 센서 브랜치 후속 (2026-12-12)

- `feat-sensor-odom`은 P0 증거 커밋 `dd374b1`에서 분기했다.
- P1-6 PhysX LiDAR 거리 노이즈 옵션을 추가했다. `--physics-lidar-noise-sigma` 단위는 m, 기본값은 0이며 `--physics-lidar`와 함께 쓸 때만 허용한다. 유효 range에만 Gaussian noise를 더하고 범위 초과는 `+inf`, 기존 invalid 값은 보존한다.
- `run_20261212T142559424139Z_jeong-xps_sensor_odom_1e3f5e37`: 합성 데이터 CPU 테스트 6 passed. 시뮬레이션 수치가 아니다. 노이즈 적합/튜닝 및 PhysX 발행은 GPU_VALIDATION_PENDING.
- 범용 mecanum 정기구학, pseudoinverse, `wheel_states` 입력 wheel odometry 노드, joint 이름 매핑·timestamp/dt/누락 관절 처리, planar 적분 및 `wheel/odom` 출력(TF 미발행)을 구현했다. 합성 계수 단위 시험은 직진·횡이동·회전·대각선·역기구학 복원을 포함한다. **실제 로봇 joint 이름과 행렬은 확인되지 않아 기본 설정은 비어 있으며 미확정**이다. 센서 모드에서 이를 제공하지 않으면 launch가 명확히 실패한다.
- `sensor_odom:=false`가 기본값이다. true일 때만 wheel odometry와 별도 `ekf_sensor.yaml`을 사용하며 EKF가 `odom→base_link`를 단독 발행하고 GT odom은 융합 입력에서 제외한다. covariance와 센서 특성은 초기값이며 튜닝되지 않았다.
- CSV/ROS 입력용 `odom_compare.py`는 공통 GT 시간축 보간, 초기 정렬, 위치/yaw 오차 및 누적 drift를 계산한다. 합성 자료 기반 CSV/JSON/PNG 출력을 시험했다.
- CPU 검증: 최종 `run_20261212T150824855217Z_jeong-xps_sensor_odom_679d26f3`에서 P0 106개와 wheel/comparator 20개 테스트 통과, `py_compile` 통과. 결과 아티팩트에 중복 파일명 snapshot 오류가 있어 소스 snapshot을 보완 기록했다. `run_20261212T151056304670Z_jeong-xps_sensor_odom_5e6dba51`에서 표준 CPU colcon build 및 `wheel_odometry`, `odom_compare` 설치 확인. `run_20261212T150131598695Z_jeong-xps_sensor_odom_ec6439ae`에서 미설정 실제 계수의 명시적 launch 거부 확인.
- `experiments/COLCON_IGNORE`는 실험 snapshot 안의 복사된 setup.py를 colcon package로 중복 탐색하는 문제를 막는다. 이전 실패 run도 보존했다.
- 미완료: Isaac IMU 그래프/토픽 발행, 실제 wheel joint 상태를 시뮬레이터에서 `JointState`로 발행하는 그래프, 로봇별 graph prim 연결 확인, P2 4대 구성 검토. 현재 wheel odometry 노드는 실제 `JointState` 메시지를 소비하지만 시뮬레이터 발행 경로는 아직 구현되지 않았다.
- GPU_VALIDATION_PENDING: 실제 USD 계수/순서 확인, IMU 및 joint state 런타임 발행, EKF/TF/Nav2 동작, 실제 센서 시간·QoS, 4대 시뮬레이션. 이 브랜치의 마지막 작업 커밋 전 기준은 `fc3e8b1`; 후속 센서 구현은 현재 로컬 변경분이다.

## 우현님께 전달

PR #30 기반 주행 안정화 변경을 별도 브랜치에 커밋했습니다. wait/park 임시 좌표와 거리 회귀 검사를 추가했고, 안전 검증 전 자동 양보 기본 활성화를 껐습니다. CPU 단위 테스트는 통과했으며 실제 이동·양보 안전은 GPU 확인이 필요합니다.
