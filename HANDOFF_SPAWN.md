# 4대 스폰 및 Bringup 인수인계

> 이 문서는 통합 이전의 진행·검증 기록이다. 현재 상태는 [PR #51 통합 상태](docs/PR51_BASELINE.md) · [실행 매뉴얼](docs/PR51_RUNBOOK.md)를 참고한다.

## 1차 통합 기준

B 조합을 사용한다. 기존 USD와 복제 코드는 robot1~4 스폰을 이미 구성한다. robot1 장면의 로봇 Prim, TCP, Action Graph 및 설정된 외부 센서를 복제하고 경로와 namespace를 치환한다. 그래프는 USD에 저장된 것을 사용한다. `graphs.py`의 신규 그래프 작성 경로는 TODO이며 기본 비활성이다. 별도 로봇별 USD는 필요하지 않다.

| ID / ROS namespace | 로봇 Prim | Action Graph | 충전소 / 초기 위치 (m, m, rad) |
|---|---|---|---|
| robot1 | /World/robot1 | /World/Robot1ROS2 | charge_A / -15.5, -7.7, 1.570796 |
| robot2 | /World/robot2 | /World/Robot2ROS2 | charge_B / -12.5, -7.7, 1.570796 |
| robot3 | /World/robot3 | /World/Robot3ROS2 | charge_C / -15.5, -10.3, 1.570796 |
| robot4 | /World/robot4 | /World/Robot4ROS2 | charge_D / -12.5, -10.3, 1.570796 |

중심 간 최단 거리는 설정 좌표 기준 2.6 m이다. 실제 USD collider 및 arm 자세 간섭은 GPU에서 확인한다. robot1은 복제 원본이자 유일한 /clock 발행자다. 생성 장면은 원본과 같은 디렉터리의 *_spawn.usda에 매번 생성되며 원본 레이어 내용에서 다시 시작한다. 기존 GPU 시작 잠금 및 팀 DDS 설정을 유지한다.

로봇별 /robotN/cmd_vel, /robotN/odom, /robotN/scan을 사용한다. 실제 주행용 EKF 출력은 /robotN/odometry/filtered이다. /robotN/tf 및 /robotN/tf_static에서 접두사 없는 프레임을 사용한다. AMCL은 map→odom, EKF는 odom→base_link를 담당한다. 복제 그래프의 Clock과 OdomTF는 제거하고, 선택한 장면 그래프별 OdomTF도 세션 레이어에서 비활성화한다. PhysX 옵션은 로봇별 /scan을 발행하고 저장된 scan 그래프를 비활성화한다. Collision Monitor 및 안전 정지 설정을 유지한다.

`pc_a.launch.py`는 `robots` 기본값으로 공용 설정 전체를 사용한다. 통합 래퍼는 기본 robot1,robot2와 안전 플래그 false를 유지하고 `robots` 재지정을 받는다. 로봇 Launch는 기존 `ns`에 ID를 전달한다. `sensor_odom`, `wheel_kinematics_file`, `use_sim_time`, `fake_manip`, `fake_nav`, `scan_refine` 전달을 확인했다. Ground Truth 기본값은 `sensor_odom:=false`, 시간 기본값은 `use_sim_time:=true`다. 중복 ID와 알 수 없는 ID는 시작 전에 거부한다. 복제 또는 명시적 선택에서 필수 Prim이 없으면 시작을 중단한다. AMCL 설정 임시 파일은 실행마다 분리한다.

`/robotN/move_to`, `/robotN/amcl_pose`, `/robotN/pick_place`, `/control/status`, `/work/request` 계약과 MoveTo 결과 처리를 보존했다. 현재 기준의 PC B 실제 백엔드 선택값은 `reservations`(기본) 및 `rmf`(stub)이다. 상위 담당자에게 통합 브랜치의 실제 백엔드 인자 및 FSM 허용 로봇 목록을 확인 요청한다. B에서는 robot3·robot4에 작업을 할당하지 않아야 한다.

## GPU 실행 명령

두 터미널 모두 대상 GPU 검증용 동일 ROS_DOMAIN_ID를 사용한다. 아래는 독립 도메인 158 예시다. 동일 호스트 격리에서 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST를 유지한다. 멀티 PC 통합은 팀 DDS/도메인 설정을 적용한다. Isaac 터미널에서 저장소 루트, ROS 터미널에서 해당 브랜치를 빌드한 Jazzy overlay를 사용한다. 모든 GPU 조합은 미실행이다.

| 조합 | Isaac 터미널의 로봇 인자 | ROS 터미널의 로봇 인자 |
|---|---|---|
| A 기존 2대 주행 | robot1,robot2 | robot1,robot2 |
| B 기존 4대 스폰, 2대 주행 | robot1,robot2,robot3,robot4 | robot1,robot2 |
| C 기존 4대 독립 주행 | robot1,robot2,robot3,robot4 | robot1,robot2,robot3,robot4 |
| D 센서 1대 | robot1 | robot1 |
| E 센서 2대 | robot1,robot2 | robot1,robot2 |
| F 센서 4대 | robot1,robot2,robot3,robot4 | robot1,robot2,robot3,robot4 |

A–C 예시는 아래 B의 목록을 표에 따라 조정한다.

```bash
ROS_DOMAIN_ID=158 isaacpjt/repair_shop/run_isaac.sh --headless --physics-lidar --robots robot1,robot2,robot3,robot4
ROS_DOMAIN_ID=158 ros2 launch repair_bringup pc_a_integration.launch.py robots:=robot1,robot2 sensor_odom:=false
```

D–F는 센서 파일, 실측 설정 및 주행 시작 조건이 준비될 때까지 **BLOCKED**다. 아래 D의 두 목록을 표에 따라 조정한다. 두 설정 파일에는 같은 검증된 wheel 이름과 순서를 반영한다. 현재 Launch의 wheel 설정 파일 인자는 한 번에 선택한 로봇 간 동일 파일을 사용한다. 실제 USD에서 관절 이름 또는 계수가 로봇마다 다르면 공통값을 가정하지 말고 로봇별 전달을 추가한다.

```bash
ROS_DOMAIN_ID=158 isaacpjt/repair_shop/run_isaac.sh --headless --physics-lidar --robots robot1 --sensor-odom --sensor-config /absolute/verified_sensor_input.yaml
ROS_DOMAIN_ID=158 ros2 launch repair_bringup pc_a_integration.launch.py robots:=robot1 sensor_odom:=true wheel_kinematics_file:=/absolute/verified_wheel_kinematics.yaml
```

## 센서 연결 및 재시작

계약은 `agent/sensor-input`의 `3952d8c:docs/SENSOR_INPUT_CONTRACT.md`에서 확인했다. `run_sim.py`에서 Bridge 로딩 후, 복제 Stage가 열린 상태에서 첫 reset 전에 로봇별 `sensor_input.SensorInput`을 생성한다. 설정 YAML의 최상위 키는 robotN이다. 각 설정에 `articulation_root`, `imu_parent`, `imu_frame`, `wheel_names`, `angular_velocity_variance`, `linear_acceleration_variance`를 지정하고 필요하면 `publish_hz`를 추가한다. USD 경로·관절·분산은 **USD_PARAMETER_UNCONFIRMED**다. Isaac 센서 옵션에서 모듈·설정이 빠지면 Kit 시작 전에 오류가 난다. ROS 센서 모드는 Isaac 옵션 일치 또는 외부 센서 발행자 필요를 표시하고 기본 미검증 wheel 설정을 거부한다.

센서 step에는 물리 후 콜백에서 simulation timestamp를 전달한다. 첫 reset 및 시뮬레이션 시간 역행에 sensor.reset()을 호출하고 종료 시 콜백 해제, ROS 링크·센서 close, Kit 종료 순으로 정리한다. 공식 [Isaac Sim 5.1 Simulation Manager API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.simulation_manager/docs/index.html)를 기준으로 연결했다. 개별 리스폰은 이 진입점에 없다. 전체 재시작 시 ROS Bringup도 함께 재시작하여 EKF, AMCL, 센서 큐 및 /clock epoch를 다시 초기화한다. GUI 내부 reset의 타이밍 및 메시지 잔존은 GPU에서 확인한다.

센서 담당자에게 실제 모듈, verified USD 설정, wheel 순서 및 부모 TF 검증을 요청한다. 통합 담당자는 /robotN/imu 및 /robotN/wheel_states, wheel/odom, EKF/TF의 유효성과 단절 시 주행 차단을 확인해야 한다. 저장된 GT /odom은 센서 EKF 입력과 다른 토픽으로 남는다. 센서 EKF는 wheel/odom 및 imu를 사용하고 동일한 filtered 출력 및 TF edge의 소유자는 하나다. 양쪽 모드 인자 일치를 시작 전에 확인한다. 자동 센서 readiness/단절 정지 연동은 미완료다.

## CPU 결과 및 증거

- Run `run_20261212T164454227110Z_jeong-xps_four_robot_bringup_ad011e8b`에서 초기 목록/오류 테스트 8개 통과.
- Run `run_20261212T164528949276Z_jeong-xps_four_robot_bringup_825fa87b`에서 Ground Truth 변경 후 60개 통과.
- Run `run_20261212T164732158190Z_jeong-xps_four_robot_bringup_be58c291`에서 센서 연결 추가 후 60개 통과. py_compile 및 git diff --check 통과.
- 증거는 `experiments/four_robot_bringup/<run-id>/`의 commands.sh, report.md, metadata.json, logs/stdout-stderr.log 및 config/에 있다. 자원 CSV는 wall time 기준이다. 실제 위치·속도·센서 주기·TF 지연·GPU 메모리 및 물리 충돌 측정은 N/A. 실제 ROS 그래프와 Fake Smoke는 NOT TESTED.
- P0 `4f76a38` 및 P1 `fc3e8b1` 전체 stable patch-id는 다르다. experiments/ 범위 patch-id는 둘 다 `b2365850dc098f86e70d11e0e8840462a730f372`이고 전체 변경 범위 차이는 HANDOFF.md 이력 문맥이다. 이전 실험 증거 패치는 동일하다.

### GPU 검증 순서

A에서 기존 두 대의 MoveTo, scan, 충돌 정지와 FSM 완료 계약을 확인한다. B에서 네 Prim 및 namespace별 scan을 확인한 뒤 robot1·robot2 실주행과 FSM 시나리오를 확인한다. C는 독립 Nav2 4대 및 유일한 /clock, 로봇별 TF edge를 검증한다. 네 대 자동 양보는 사용하지 않는다. 센서 검증은 D에서 두 입력의 timestamp/주기, 정지/직진/횡이동/회전, reset 및 입력 단절을 검사한 뒤 E와 F로 확장한다.

### 변경 파일 및 코드 커밋

- Isaac 진입점 및 스폰 검증: `isaacpjt/repair_shop/run_sim.py`, `isaacpjt/repair_shop/spawn.py`
- Launch: `repair_bringup/launch/{robot,pc_a,pc_a_integration}.launch.py`
- CPU 계약 검증: `repair_bringup/test/test_spawn_bringup.py`
- Ground Truth 커밋 `c4756342f191b982a8996eee0980ee870b274643`
- 센서 연결 최종 코드 커밋 `4b35b491c44322f2c84e059d19c3d871ebe7c561`

CPU 재현은 저장소 루트에서 실행한다. 아래 명령의 run ID를 바꾸면 이전 두 비교 실행의 명령을 확인할 수 있다. 이전 결과 재현은 각 metadata.json의 기준 커밋에 해당 run의 config 스냅샷을 적용한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=158 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/repair_common:$PWD/isaacpjt/repair_shop:$PWD/repair_navigation:${PYTHONPATH:-}"
bash experiments/four_robot_bringup/run_20261212T164732158190Z_jeong-xps_four_robot_bringup_be58c291/commands.sh
```

### 센서 모듈 공개 후 확인

센서 담당 커밋 `abf4584`의 실제 생성자와 step/reset/close 시그니처가 Bringup 호출과 일치한다. 별도 임시 디렉터리에 해당 커밋의 모듈과 테스트를 추출했다. 첫 실행 `run_20261212T165023763585Z_jeong-xps_four_robot_bringup_8bc1a667`은 테스트용 PYTHONPATH에서 ROS 경로가 빠져 수집 오류가 발생했다. Jazzy setup을 적용하고 PYTHONPATH를 보존한 `run_20261212T165033913065Z_jeong-xps_four_robot_bringup_80bf19b9`에서 6개가 통과했다. 이 검사는 모듈 CPU 단위 테스트이며 Kit 및 ROS 주행 동작은 GPU_VALIDATION_PENDING이다. 센서 커밋은 통합 담당자가 포함해야 한다.

원본 증거는 jeong-xps의 로컬 `/tmp/repair-spawn-sensor-verify/four_robot_bringup/`에 있으며 위 순서대로 202315 B, 249857 B이다. 해당 호스트에서 각 run의 commands.sh, metadata.json 및 logs/stdout-stderr.log를 열 수 있다. 공동 저장소 증거에는 명령, 메타데이터, 원본 출력 및 요약을 보존했다.

## 후속 안전성 강화 및 1차 통합 (2026-12-13)

후속 코드 커밋은 `5555c6f`다. 이 절의 실행 조합 및 센서 시작 조건을 적용한다.

### 주행 명령과 모드 계약

기존 Nav2 및 terminal alignment 명령이 사용하는 경로는 아래와 같다.

```text
cmd_vel_nav → velocity_smoother → cmd_vel_smoothed → Collision Monitor
             Collision Monitor → cmd_vel_monitored → MoveTo의 DriveGate → cmd_vel
```

로봇별로 Collision Monitor의 출력 토픽만 Launch가 변경한다. `Stop` 영역, scan 소스 및 0.35초 source timeout은 유지한다. 후단 릴레이가 최종 cmd_vel의 단일 발행자이며 센서 장애 시 동일 발행자가 0을 전달한다. 직접 /robotN/cmd_vel을 발행하는 Teleop이나 별도 노드는 이 경로를 우회하므로 이 구성에서 병행하지 않는다. 센서 모드에서는 MoveTo가 보유한 활성 이동만 전달한다. RViz에서 NavigateToPose에 직접 요청하는 방식은 센서 모드 지원 범위 밖이다.

Isaac은 초기화가 성공한 뒤 각 로봇의 `/robotN/drive_mode`에 문자열 `ground_truth:<session>`, `sensor:<session>` 또는 `parked:<session>`를 wall time 기준 5 Hz 목표로 반복 발행한다. 새 세션은 고유 ID를 사용한다. Launch는 기본적으로 heartbeat를 요구한다. 기존 외부 GT 발행자와 별도로 연결할 때만 `require_sim_mode:=false`를 사용할 수 있으며 이 경우 모드 메시지가 없는 동안 자동 일치 검증을 수행할 수 없다. 센서 모드는 heartbeat가 필수다.

| Isaac / ROS | 동작 |
|---|---|
| Ground Truth / Ground Truth | 일치 heartbeat 후 기존 주행 및 terminal alignment 사용 |
| Sensor / Sensor | 일치 heartbeat와 유효한 입력, EKF 출력 및 TF가 준비되면 MoveTo 허용 |
| Ground Truth / Sensor | 불일치 진단, MoveTo 거부, 최종 명령 차단 |
| Sensor / Ground Truth | 불일치 진단, MoveTo 거부, 최종 명령 차단 |
| Parked / 어느 쪽이든 | 해당 namespace가 NAV Launch에 포함되었어도 차단 |

센서 모드는 /imu, 필수 4개 속도가 있는 /wheel_states, /odometry/filtered의 전달 시각과 header stamp를 함께 확인한다. pose, twist, 주요 covariance와 센서 수치의 NaN/Inf, 반복·역행·미래 stamp, TF 단절 및 오래된 위치결정 TF를 검사한다. IMU 프레임이 base_link와 다르면 TF 연결도 필요하다. 0.35초 freshness 기본값은 EKF 30 Hz, 센서 계약의 30 Hz와 기존 terminal alignment 기준을 참조한 초기값이다. `sensor_freshness_sec`로 조정할 수 있다. stamp 미래 오차는 최대 0.05초, 모드 heartbeat 유효 시간은 1초, watchdog 확인 주기는 wall time 기준 0.05초다. 이 값들은 GPU 측정 전 초기 설정이다.

주행 도중 이상을 확인하면 watchdog이 명령을 막고 현재 MoveTo를 실패 처리한다. 사용자가 취소한 경우 기존 취소 결과를 유지한다. Nav2 goal을 취소하며 종료 결과가 확인될 때까지 이동 슬롯과 차단을 유지한다. 종료를 확인할 수 없으면 재시작 전까지 차단한다. 센서가 돌아와도 실패한 목표를 다시 보내지 않는다. GPU에서는 릴레이 과정 종료 후 Isaac 구동기가 마지막 명령을 얼마나 유지하는지 반드시 확인한다. 현재 검증은 릴레이가 동작 중인 경우의 장애 차단을 다루며, 외부 발행자나 actuator-level deadman을 검증하지 않았다.

센서 설정 누락은 Kit 시작 전에, 실제 Prim 및 센서 생성 오류는 첫 reset 전에 실패한다. 모드 heartbeat는 그 이후에 시작하므로 ROS에서 해당 센서 모드를 허용할 근거가 생기지 않는다. GT는 IMU/휠 수신을 요구하지 않는다. 시간 역행에서 freshness 캐시와 센서 baseline을 초기화하고 실행 중 목표는 중단한다. 센서 담당 `abf4584`의 Wheel Odometry 시간 점프 초기화도 최종 통합에 포함한다. EKF에는 기존 `reset_on_time_jump: true`가 있다. AMCL reset 및 이전 epoch 메시지까지 실측하려면 Isaac과 PC A를 함께 재시작한다. 물리 콜백을 먼저 해제하고 센서 Prim과 ROS 노드를 제거한 뒤 Kit를 닫는다. 전체 시작 시 원본에서 복제 장면을 재생성한다.

### 관제·DB·UI 호환성

- `repair_control/repair_control/control_node.py::ControlNode.__init__`은 기존 `robots` 인자로 관제 등록과 홈 예약 대상을 제한한다. `repair_bringup/launch/pc_b.launch.py`가 인자를 전달한다. 1차 PC A와 PC B에 동일하게 robot1,robot2를 지정한다.
- 전체 등록으로 실행해도 `clients.py::RobotHandle.online/available`이 MoveTo 및 PickPlace 서버 둘 다의 준비를 확인하고, `allocator.py::Allocator`가 가용·배터리 조건으로 필터링한다. PC A에서 3·4의 액션 서버가 없으면 자동 배정되지 않고 `to_msg`에 OFFLINE으로 표시된다. 전체 등록은 charge_C/D도 예약하고 AMCL이 없을 때 초기 홈 좌표를 남긴다. 활성 목록 제한은 해당 로봇을 상태 배열·AMCL 구독·홈 예약에서 제외한다. 3·4는 물리적으로 충전 위치를 점유하므로 1차 목적지 목록에서 해당 충전소를 사용하지 않는다.
- 재현 조건은 PC A의 2대 Launch와 PC B 기본 4대 등록을 동시에 실행한 뒤 `/control/status`의 3·4 OFFLINE, MoveTo/PickPlace action discovery, C/D 예약 표시 및 작업 배정 로그를 확인하는 것이다. PC B를 `robots:=robot1,robot2`로 바꿔 상태 배열과 예약 차이를 비교한다.
- `status_monitor.py::StatusMonitor`는 등록된 로봇의 AMCL 위치와 예약을 상태에 반영하고 DB 통계를 조회한다. GUI와 Web은 `/control/status`를 표시한다. 기존 DB·UI 경로를 사용한다. FSM의 `reservations.py::go`는 이동 전에 목표 예약을 확보하고 이전 예약을 해제하는 흐름이므로, 관제 담당자는 이동 실패 이후 목표 예약과 물리 위치가 어떻게 기록되는지 GPU에서 확인한다. 센서 모드에서 MoveTo **서버 발견**은 센서 readiness와 다르다. 추후 자동 배정에 readiness를 쓰려면 관제 담당자가 `RobotHandle.available`에 별도 주행 준비 신호를 연결하고, 등록·스폰·배정 가능 상태를 독립적으로 표현한다. 배터리 값은 그대로 유지한다.
- 현재 checkout에는 RMF Fleet Adapter 구현이 없다. `repair_control/repair_control/move_backend.py::RmfBackend`는 stub이다. RMF 담당자는 실제 Fleet Adapter 구성에서 물리 스폰과 등록 목록을 분리하고, 3·4를 1차 fleet 또는 작업 입찰에서 제외하는지 확인한다. 이 브랜치에서는 검증 가능한 기존 reservations 백엔드를 사용한다.

### 갱신한 1차 통합 명령

아래 두 PC A 명령의 DOMAIN과 DDS는 기존 설정대로 동일하게 맞춘다. 단일 호스트 검증에서 domain 158 및 localhost를 사용하며, 분산 PC 통합에서는 팀 DDS 설정을 적용한다. PC B DB 경로와 Web 포트는 이 검증에 독립적인 값을 사용한다.

```bash
# PC A / Isaac
ROS_DOMAIN_ID=158 isaacpjt/repair_shop/run_isaac.sh --headless --physics-lidar \
  --robots robot1,robot2,robot3,robot4 --navigation-robots robot1,robot2

# PC A / ROS
ROS_DOMAIN_ID=158 ros2 launch repair_bringup pc_a_integration.launch.py \
  robots:=robot1,robot2 sensor_odom:=false

# PC B / 관제
ros2 launch repair_bringup pc_b.launch.py robots:=robot1,robot2 \
  move_backend:=reservations gui:=true web:=true web_port:=8180 \
  db_path:=/absolute/integration_b/repair.db
```

A는 Isaac `--robots robot1,robot2`에서 별도 navigation subset 없이 실행한다. C는 Isaac 전체 네 대와 PC A 전체 네 대의 목록을 맞추고 양보 비활성으로 실행한다. D–F는 위 센서 실행 명령의 파일 및 목록을 사용하며 `abf4584` 포함, 검증된 USD/휠 설정, GPU 단계별 검증 전까지 물리 주행은 대기한다.

`--navigation-robots`를 사용하면 주차 로봇의 Python PhysX scan 및 SensorInput을 생성하지 않는다. `--physics-lidar`는 저장된 Scan/LidarRender를 모두 비활성화하므로 주차 로봇의 해당 스캔 이중 발행도 피한다. 내장 그래프 전체, 구동기, 팔, 물리 collider, GT odom은 유지한다. 활성 PhysX scan은 기존 simulation 10 Hz, 활성 IMU/encoder는 기존 계약의 기본 30 Hz 목표를 유지한다. 주차 로봇도 활성 로봇 센서에 보이는지 확인한다.

### GPU 자원 비교 및 담당자 전달

A와 B를 같은 호스트, GPU 드라이버, headless, PhysX, 도메인, 이동 목표 및 시뮬레이션 구간에서 비교한다. 두 조건에 ROS Nav2는 2대씩 둔다. B에서 선택한 주차 센서 최적화도 조건으로 명시한다.

```bash
# 해당 조건마다 고유 디렉터리를 지정한다. 로그 수집 종료 뒤 다음 실행을 시작한다.
python3 tools/experiment/record_run.py run --output /absolute/gpu_runs \
  --experiment four_robot_bringup --issue '#30' --isaac-version 5.1 \
  --interval 1 --condition 'B, headless PhysX, 4 spawn, 2 Nav2, 2 PhysX' \
  --log /absolute/gpu_runs/B_isaac.log -- env ISAAC_LOG_PATH=/absolute/gpu_runs/B_isaac.log \
  isaacpjt/repair_shop/run_isaac.sh --headless --physics-lidar \
  --robots robot1,robot2,robot3,robot4 --navigation-robots robot1,robot2
ros2 topic info /robot1/cmd_vel --verbose
ros2 topic info /robot1/cmd_vel_monitored --verbose
ros2 topic info /robot1/drive_mode --verbose
ros2 topic hz /robot1/scan
ros2 lifecycle get /robot1/collision_monitor
nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used --format=csv -l 1
```

A는 같은 명령에서 조건 문자열, 로그 경로 및 스폰 목록을 대체한다. record_run은 wall time 기준 CPU·RSS·GPU 측정이 가능한 환경에서 자원 CSV를 쓴다. scan 및 /clock은 수신 시각과 sim stamp를 구분한다. startup 및 고정 길이 주행 구간별 표본 수와 실패 위치를 기록한다. /robot3 및 /robot4의 pose·graph·scan 유무, 활성 Nav2 lifecycle, 발행자 수, VRAM MiB, CPU %, RSS MiB, GPU %, MoveTo 결과, 실제 정지 시점과 FSM/DB/UI 결과를 함께 비교한다.

- 센서 담당에게 요청한다. `abf4584`의 reset 경로를 포함하고 실제 USD에서 wheel 이름·순서, IMU frame/TF 및 sensor stamp가 /clock과 동일한 epoch인지 확인한다. 구독 일시 단절과 시뮬레이션 reset 직후 baseline 및 IMU 지연을 측정한다.
- 검증 담당에게 요청한다. 해당 센서 커밋과 이 브랜치의 Launch/MoveTo 변경을 함께 검토한다. 실제 Collision Monitor 출력이 private 토픽으로 연결된 후 최종 발행자가 로봇당 하나인지 확인한다. A/B 실주행 및 관제를 먼저 확인하고, D에서 IMU·wheel·EKF·TF를 하나씩 중단하여 실제 정지, action 취소/실패, 센서 복구 후 비재개, 양방향 모드 불일치 및 재시작을 확인한다. GPU와 물리 센서 수치는 현재 N/A다.

### 후속 CPU 검증 증거

| Run ID | 결과 |
|---|---|
| `run_20261212T165717261801Z_jeong-xps_four_robot_bringup_e4513ffd` | 86개 통과. 같은 프로세스 Jazzy 릴레이 확인. 샌드박스 UDP 제한 경고 보존 |
| `run_20261212T165809197107Z_jeong-xps_four_robot_bringup_b2688fa8` | 88개 통과. 초기화 예외·콜백 정리 추가. py_compile 및 diff 검사 통과 |
| `run_20261212T170154334580Z_jeong-xps_four_robot_bringup_56e4eace` | 별도 Jazzy 프로세스 두 개에서 GT 정상 전달, 단일 최종 발행자, 센서 불일치 후 0만 수신 확인 |
| `run_20261212T170325572171Z_jeong-xps_four_robot_bringup_db4034b5` | 최종 88개 통과. 4대/2대 모드, 역행 reset 및 종료 순서 mock 확인 |

Run 증거는 각 `experiments/four_robot_bringup/<run-id>/` 아래에 있다. 명령, 설정 스냅샷, stdout/stderr, 메타데이터와 wall-time CSV를 보존했다. 별도 프로세스 시험은 sandbox UDP 제한을 해제한 localhost CPU 실행이다. 실제 MoveTo–Nav2 취소 전달, 양방향 Isaac Bridge 연동, Collision Monitor 실제 센서 정지, FSM·DB·UI 전체 시나리오 및 GPU는 NOT TESTED다.

재현은 저장소 루트에서 실행한다.

```bash
export ROS_DOMAIN_ID=158 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash experiments/four_robot_bringup/run_20261212T170325572171Z_jeong-xps_four_robot_bringup_db4034b5/commands.sh
export EXPERIMENT_RUN_DIR="$PWD/experiments/four_robot_bringup/run_20261212T170154334580Z_jeong-xps_four_robot_bringup_56e4eace"
bash "$EXPERIMENT_RUN_DIR/commands.sh"
```

## 주행 장애 복구 검증 및 GPU 실행 인수인계

실행 전 점검, 6개 조합, ROS 진단 명령, 안전한 GT 복귀와 자원 비교 양식은 [GPU_BRINGUP_CHECKLIST.md](docs/GPU_BRINGUP_CHECKLIST.md)에 있다. 1차 통합은 4대 스폰, PC A·B 각각 2대 활성화가 기본이다. 4대 UI 표시가 필요하면 PC B에 전체 네 대를 등록하고 PC A의 3·4 MoveTo/PickPlace가 미실행인지 확인한다. 기존 관제는 3·4를 OFFLINE 및 초기 홈 좌표로 표시하고 작업에서 제외한다. 실제 3·4 위치나 액션 가용 여부와 별개인 배정 정책이 필요하면 상위 관제 담당자가 상태 모델과 배정 허용 목록을 분리해야 한다. PC C의 기존 Launch는 Detect 서버이며 웹은 PC B에서 제공하고 PC C의 브라우저로 접속할 수 있다.

후속 코드 커밋 `0f9e167`에서 Collision Monitor 출력 자체가 중단되는 경우도 처리했다. 마지막 비영 명령 이후 wall time 0.35초가 지나면 같은 최종 릴레이가 0을 내고 활성 MoveTo의 장애를 유지한다. ROS header freshness는 시뮬레이션 시계, 수신 단절과 watchdog은 monotonic/steady wall time을 사용한다. 릴레이 재시작 뒤 활성 MoveTo가 없는 센서 모드는 이전 비영 명령을 전달하지 않는 것을 CPU mock으로 확인했다. 실행 중 릴레이의 강제 종료와 구동기 내부 명령 보존 시간은 이 시험의 범위 밖이다. USD crate와 Python 소스에서 검증 가능한 구동기 명령 timeout을 찾지 못했다. Codex 3은 GPU에서 IPC/ROS 경로의 발행자와 구동기 timeout을 확인하고, 프로세스 단독 재시작 대신 Nav2와 Isaac을 함께 재초기화한다.

### 실제 ROS Action 재현

실제 MoveTo 서버와 `NavigateToPose` Action test double을 Jazzy DDS에서 연결했다. 센서 및 /clock은 합성 데이터이며 Collision Monitor 출력 경계에는 합성 Twist를 넣었다. 시험은 준비 전 거부, 정상 수락, 장애 후 최종 속도 0과 상위 ABORTED, 하위 취소 요청, 복구 후 이전 명령 차단, 하위 terminal 상태 이후 새 목표 수락을 확인한다. 취소가 거부돼도 하위 목표를 강제로 완료시키기 전까지 차단했다. 실제 240초 Nav2 timeout과 응답 미확인 상태의 복구는 GPU 또는 후속 장시간 시험 항목이다.

전체 colcon 대신 변경하지 않은 `repair_interfaces`만 격리 경로에 빌드했다. 초기 빌드는 약 41.4초 wall time에 성공했다. 원래 colcon 출력은 이 호스트의 `/tmp/repair-spawn-action-log/latest_build/repair_interfaces/`에 있다. `stdout_stderr.log`는 124760 B이다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=158 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base /tmp/repair-spawn-action-log build --base-paths repair_interfaces \
  --build-base /tmp/repair-spawn-action-build --install-base /tmp/repair-spawn-action-install \
  --packages-select repair_interfaces
source /tmp/repair-spawn-action-install/local_setup.bash
export PYTHONPATH="$PWD/repair_common:$PWD/repair_navigation:${PYTHONPATH:-}"
python3 repair_navigation/test/runtime/move_to_sensor_fault.py delay imu
python3 repair_navigation/test/runtime/move_to_sensor_fault.py reject imu
```

Codex 1은 실제 IMU 및 휠 stamp와 /clock epoch, reset 후 baseline, 센서 QoS 및 발행 주기를 GPU에서 확인한다. Codex 3은 `abf4584` 또는 검토된 후속 센서 커밋을 최종 통합에 포함하고, 실제 Collision Monitor 출력 단절부터 Isaac actuator 정지까지 검증한다. 상대 PC의 DDS, 실제 Isaac 재시작, Nav2 전체 lifecycle 및 FSM·DB·UI 실동작은 GPU 검증 대기다.

### 장애 복구 Run 결과

- `run_20261212T171057933024Z_jeong-xps_move_to_fault_0d2b5d89` — IMU 단절 및 취소 지연/거부 각 1회, 실제 Jazzy Action 통신 PASS.
- `run_20261212T171252205261Z_jeong-xps_move_to_fault_6efbeea2` — CPU 90개 및 Action 7조건 PASS.
- `run_20261212T171517882064Z_jeong-xps_move_to_fault_540ffe4b` — 최종 CPU 90개, py_compile, git diff --check 및 Action 8조건 PASS. 조건은 IMU·Wheel·EKF·clock·heartbeat·세션 재시작·후단 입력 단절과 IMU 단절 시 취소 거부다.

최종 Run의 `action_metrics.csv`는 조건당 1표본이다. 합성 장애를 시작한 wall monotonic 시각에서 최초 0 Twist 수신까지 IMU·Wheel·EKF·clock·명령 단절은 약 0.35–0.40초, heartbeat는 1.00초, 합성 세션 재시작은 0.04초였다. 물리 정지 지연, 감속 및 정지 거리는 N/A다. rclpy 테스트 종료 중 일부 조건에서 Destroyable 경고가 발생했다. 이 경고와 원본 stdout/stderr를 보존했으며 각 목표 상태 및 속도 차단 assertion은 통과했다. 시험 중 실제 Collision Monitor 노드와 Isaac 구동기는 실행하지 않았다.

세 Run의 명령, 설정 원본과 출력은 `experiments/move_to_fault/<run-id>/`에 보존했다. 최종 Run의 전체 명령을 재현하려면 위 격리 인터페이스 빌드 후 저장소 루트에서 `bash experiments/move_to_fault/run_20261212T171517882064Z_jeong-xps_move_to_fault_540ffe4b/commands.sh`를 실행한다.
