# GPU PC 사전 점검 및 1차 통합

> **기록 문서 (12/15 이전 기준).** 장소 이름 · 좌표 · 실행 명령이 지금과 다를 수 있다. 현재 실행은 [SETUP](SETUP.md) · 구현 · 검증 상태는 [로드맵](ROADMAP.md#지금까지) · 장소는 [OPS_CONFIG](OPS_CONFIG.md).

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

## 실행 전 확인

저장소 루트에서 검사한다. 아래 경로는 GPU 장비에서 승인된 실제 값으로 지정한다. PC A ROS 터미널은 현재 통합 checkout에서 빌드한 overlay만 적용한다. 승인된 운영 DDS 설정은 그대로 사용한다. 단일 호스트 시험에서는 domain 158 및 LOCALHOST를 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
source /absolute/integration_ws/install/local_setup.bash
git rev-parse HEAD
printenv ROS_DISTRO ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_AUTOMATIC_DISCOVERY_RANGE
printf '%s\n' "$AMENT_PREFIX_PATH"
ros2 pkg prefix repair_bringup
ros2 pkg prefix repair_navigation
ros2 pkg prefix repair_interfaces
ros2 launch repair_bringup pc_a_integration.launch.py --show-args
ros2 launch repair_bringup pc_b.launch.py --show-args
python3 -c 'import rclpy, yaml, numpy; from repair_interfaces.action import MoveTo'
```

출력 경로가 통합 workspace와 일치하고 Jazzy인지 확인한다. RMW 미지정은 설치 기본값을 의미하므로 실제 구현을 확인한다. Isaac 시작 스크립트는 Fast DDS와 저장소의 기존 프로파일을 사용한다. 별도 Isaac 터미널에서 다음을 검사한다.

```bash
test -x "${ISAAC_DIR:-$HOME/isaacsim}/python.sh"
test -d "${ISAAC_DIR:-$HOME/isaacsim}/exts/isaacsim.ros2.bridge/jazzy/lib"
test -s isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd
test -r fastdds_whitelist.xml
nvidia-smi
```

설치 버전은 GPU PC의 Isaac 설치 정보와 Kit 시작 로그에서 5.1인지 확인한다. USD crate의 파일 존재만으로 referenced layer, payload 또는 텍스처를 검증할 수 없다. Stage를 열 때 asset resolver 오류, 누락 레이어 또는 잘못된 Prim이 있으면 이동을 요청하지 않는다. 필요 시 Isaac GUI의 Stage 및 로그에서 경로를 확인한다.

센서 모드는 `sensor_input.py`가 통합 checkout에 포함되어야 한다. Isaac의 검증된 YAML에서 active robot마다 articulation/IMU parent/frame, 휠 이름 및 분산을 확인한다. ROS wheel YAML의 wheel 순서가 동일하고 유한한 12개 계수 및 4개 실제 이름이 있는지 확인한다. `sensor_odom:=true`에는 `use_sim_time:=true`가 필수다. 센서 유형, USD 값 또는 파라미터 파일이 미확정이면 센서 조합은 대기한다.

## 실행 조합

모든 행에서 Isaac은 `isaacpjt/repair_shop/run_isaac.sh --headless --physics-lidar`, ROS는 `ros2 launch repair_bringup pc_a_integration.launch.py`로 시작한다.

| 단계 | Isaac 인자 | ROS 인자 |
|---|---|---|
| 1. GT 2대 | `--robots robot1,robot2` | `robots:=robot1,robot2 sensor_odom:=false` |
| 2. GT 4대 스폰, 2대 주행 | `--robots robot1,robot2,robot3,robot4 --navigation-robots robot1,robot2` | `robots:=robot1,robot2 sensor_odom:=false` |
| 3. GT 4대 주행 | `--robots robot1,robot2,robot3,robot4` | `robots:=robot1,robot2,robot3,robot4 sensor_odom:=false` |
| 4. 센서 1대 | `--robots robot1 --sensor-odom --sensor-config /absolute/sensor.yaml` | `robots:=robot1 sensor_odom:=true wheel_kinematics_file:=/absolute/wheels.yaml` |
| 5. 센서 2대 | 4단계에서 목록을 robot1,robot2로 변경 | 4단계에서 목록을 robot1,robot2로 변경 |
| 6. 센서 4대 | 4단계에서 목록을 robot1,robot2,robot3,robot4로 변경 | 4단계에서 목록을 robot1,robot2,robot3,robot4로 변경 |

단계 2의 관제 등록과 화면을 다음 중 하나로 구성한다. PC B 실행 전 DB의 부모 디렉터리가 존재하는지 확인한다.

```bash
# A. 1차 통합 기본. 상태 배열과 GUI/Web에는 robot1/2가 표시된다.
ros2 launch repair_bringup pc_b.launch.py robots:=robot1,robot2 \
  move_backend:=reservations gui:=true web:=true web_port:=8180 \
  db_path:=/absolute/integration_a/repair.db

# B. 4대 표시. 3/4의 MoveTo 및 PickPlace가 양쪽 모두 미실행임을 먼저 확인한다.
ros2 launch repair_bringup pc_b.launch.py robots:=robot1,robot2,robot3,robot4 \
  move_backend:=reservations gui:=true web:=true web_port:=8180 \
  db_path:=/absolute/integration_b/repair.db
```

B의 robot3/4는 기존 액션 readiness 검사 때문에 OFFLINE이며 배정 대상에서 제외된다. 실시간 AMCL 대신 홈 초기 좌표가 표시되고 charge_C/D도 초기 예약 목록에 들어간다. 이 구별은 자동 배정 전용 설정을 제공하지 않는다. 3/4 액션이 실행돼도 작업을 금지하거나, 실제 live pose를 표시하면서 배정만 제한하려면 상위 관제의 명시적 배정 허용 목록이 필요하다.

GUI와 Web 서버는 PC B의 위 Launch가 시작한다. PC C에서 브라우저를 사용할 경우 기존 Web 페이지 `http://<PC-B-IP>:8180`와 기존 rosbridge 연결을 확인한다. 저장소의 `pc_c.launch.py`는 GUI/Web Launch가 아니라 Detect 서버 Launch다. PC C가 비전 역할도 맡는 통합 환경에서 기존 비전 명령 `ros2 launch repair_bringup pc_c.launch.py`를 별도로 사용한다.

## 실행 중 진단

각 활성 로봇에 반복한다. `timeout` 종료가 메시지 없음인지, 발행 빈도 확인 명령의 의도된 종료인지 구분한다. `/tf` remapping은 namespace 분리를 위해 필수다.

```bash
ros2 node list
ros2 topic list
ros2 action list -t
ros2 topic info /clock --verbose
timeout 5s ros2 topic echo /clock --once
robot=robot1
timeout 5s ros2 topic echo "/$robot/drive_mode" --once
ros2 action info "/$robot/move_to"
ros2 action info "/$robot/navigate_to_pose"
ros2 topic info "/$robot/cmd_vel" --verbose
ros2 topic info "/$robot/cmd_vel_monitored" --verbose
ros2 topic info "/$robot/odometry/filtered" --verbose
timeout 5s ros2 topic echo "/$robot/odometry/filtered" --once
timeout 8s ros2 run tf2_ros tf2_echo map base_link --ros-args \
  -r "/tf:=/$robot/tf" -r "/tf_static:=/$robot/tf_static" -p use_sim_time:=true
ros2 lifecycle get "/$robot/collision_monitor"
ros2 lifecycle get "/$robot/controller_server"
ros2 lifecycle get "/$robot/amcl"
ros2 param get "/$robot/move_to_server" drive_gate
ros2 param get "/$robot/move_to_server" sensor_odom
ros2 param get "/$robot/move_to_server" use_sim_time
timeout 8s ros2 topic hz "/$robot/scan"
# 센서 단계에서 추가
timeout 5s ros2 topic echo "/$robot/imu" --once
timeout 5s ros2 topic echo "/$robot/wheel_states" --once
```

- 공통 통과 조건은 활성 lifecycle, 전진하는 단일 /clock, 유효한 로봇별 TF 및 EKF, MoveTo 서버 1개, heartbeat 1개, gate를 통한 최종 발행자 1개다. 최종 토픽 출처는 MoveTo 노드이며 Collision Monitor의 출력은 `cmd_vel_monitored`다. 로그의 초기 `Drive blocked`가 스폰 직후 일시적으로 나타날 수 있다. 필요한 입력이 준비된 뒤에도 지속되면 이동을 시작하지 않는다.
- 1단계에서 기존 2대 경로와 FSM 한 사이클을 확인한다. 2단계는 Isaac에서 4개 Prim, ROS에서 2개 MoveTo, 3/4의 parked heartbeat 및 관제 배정 제외를 확인한다. 3단계는 네 namespace의 독립 주행과 충돌 감시를 확인한다.
- 4단계는 하나의 센서 로봇에서 IMU, Wheel, EKF, TF 누락을 각각 시험한다. 비영 속도 중단, MoveTo 결과, 하위 목표 종료와 복구 후 비재개를 확인한 후 5–6단계로 확대한다.
- 예상치 못한 비영 속도, heartbeat 불일치, 잘못된 publisher, 지속적인 TF 오류, 누락 에셋, clock 정지·reset, Nav2 비활성, 이전 goal의 종료 미확인은 중단 조건이다. 릴레이 프로세스가 종료되면 ROS 차단 코드도 실행되지 않는다. 현재 checkout에서 Isaac 구동기의 최종 명령 보존 시간을 확인할 소스나 검증 자료가 없다. 로봇이 움직이지 않는 조건에서 명령 발행자 중단 시 구동기 timeout을 따로 확인한다. 구동기 timeout이 없다면 ISAAC 측 명령 소비 경로에 단일 wall-time lease를 두고 물리 제어 입력을 만료 시 0으로 초기화하는 보완을 검토한다.
- GT 복귀는 작업 요청 중단, 새 goal 차단, 잔류 Nav2 목표 및 물리 정지 확인, PC A Bringup과 Isaac 종료, 센서 모드 옵션을 제거한 GT 재기동, preflight 재검증 순서로 한다. ROS 릴레이만 단독으로 재시작해 이전 Nav2 목표를 이어가지 않는다. 이전 세션의 임시 파일 및 로그는 새 실행 전에 별도 보존한다.

## 성능 측정 기록

[HANDOFF_SPAWN.md](archive/HANDOFF_SPAWN.md)의 `record_run.py` GPU 명령에서 조건 식별자를 바꿔 위 여섯 조합을 별도 Run ID로 기록한다. 모두 같은 GPU 드라이버, 맵, headless, DDS, 워크로드 및 벽시계 측정 구간을 사용한다. 시작 구간과 정상 주행 구간의 표본을 구분한다.

```bash
nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used --format=csv -l 1
timeout 20s ros2 topic hz /robot1/scan
timeout 20s ros2 topic hz /robot1/imu
timeout 20s ros2 topic hz /robot1/wheel_states
timeout 20s ros2 topic hz /robot1/odometry/filtered
timeout 20s ros2 topic delay /robot1/odometry/filtered --use-sim-time
```

| 측정 | 단위 및 시간 기준 | 기록 내용 |
|---|---|---|
| CPU, RAM, GPU, VRAM | %, MiB, %, MiB. wall time | 자원 CSV, 샘플 수, 피크 및 중앙값 |
| RTF | Δ simulation seconds / Δ wall seconds | 같은 구간의 /clock 시작/끝 값과 monotonic 수신 시각. pause/reset 별도 표기 |
| IMU·Encoder·LiDAR·EKF | Hz | 각 로봇의 wall 수신율과 header stamp 간격의 simulation rate를 구분 |
| TF | ms, 같은 sim clock epoch | map→base_link transform stamp와 동시 /clock 차이. reset·expiry 구간 분리 |
| MoveTo | 성공 수 / 목표 수 | 거부·실패·취소·timeout 분리. 최초 0 속도 관측 및 물리 정지 각각 timestamp 기록 |

GT의 IMU/Encoder 등 미사용 항목은 N/A로 표시한다. 현재 CPU 결과는 물리 감속·정지 거리, GPU 부하 또는 장시간 성능을 측정하지 않았다.
