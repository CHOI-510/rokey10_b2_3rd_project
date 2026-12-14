# 센서 주행 인수인계

> 이 문서는 통합 이전의 진행·검증 기록이다. 현재 상태는 [PR #51 통합 상태](../PR51_BASELINE.md) · [실행 매뉴얼](../PR51_RUNBOOK.md)를 참고한다.

브랜치 `agent/sensor-input`. 기준 P1 `9c5904950e9daf03b22b53a05ab9508c17cd0e5d`.
연결 계약 최초 커밋 `3952d8c`, 센서 구현 `abf4584`, 마지막 소스 수정
`82c539b`. 이 문서를 포함한 최신 브랜치 SHA는 `git rev-parse HEAD`로 확인한다.

## 저장 USD와 기존 주행

- OpenUSD 26.11로 `isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd`를 열었다. 1 stage unit = 1 m, Z-up. `/World/robot1/chassis_link`는 rigid body 및 articulation root이며 기존 Odometry/Actuation 대상이다.
- `Actuation.inputs:jointNames` 기준 순서는 `front_left_wheel`, `front_right_wheel`, `rear_left_wheel`, `rear_right_wheel`. 각각 revolute joint, rocker 로컬 +Y 축이며 관절 프레임 회전은 identity다. 차체 기준 바퀴 중심은 (±0.319, ±0.2755, 0.050) m, wheelbase 0.638 m, track 0.551 m이다.
- 각 휠의 00번 roller 로컬 축을 읽었다. XY 투영의 방향은 FL/RR −45°, FR/RL +45°다. 00번 collider 꼭짓점의 휠 축 기준 최대 radial extent는 네 휠 모두 약 0.0759 m이다. 유효 구름 반경, 하중에 따른 변화, 실제 속도 부호는 `USD_PARAMETER_UNCONFIRMED`다.
- 저장 그래프는 cmd_vel의 [vx, vy, wz]를 4개 DotProduct로 보내고 결과를 Actuation에 연결한다. 네 `inputs:b`에는 USD 값과 연결이 모두 없다. Isaac에서 확정 구동 행렬을 가져와 기구학 계산과 비교한다. 운영 wheel YAML은 비어 있다.
- P0 마지막 커밋과 P1 대응 커밋의 전체 stable patch ID는 다르다. `experiments/`로 제한하면 둘 다 `b2365850dc098f86e70d11e0e8840462a730f372`이며, `HANDOFF.md`에는 P1 문구 차이가 있다.

## 연결 및 안전 조건

[연결 계약](../SENSOR_INPUT_CONTRACT.md)의 `SensorInput`을 로봇별로 생성한다.
Kit의 sensor physics 확장과 ROS 2 Bridge를 켜고 first Play 전 생성,
physics step 후 `step(world.current_time)`, reset 시 `reset()`, 종료 및
리스폰 전 `close()`를 호출한다. Codex 2 담당 공개 인자는
`sensor_odom:=true`와 `wheel_kinematics_file:=<검증 YAML>`이다.
GT 기본 경로는 `sensor_odom:=false`이다.

`/robotN/imu`는 검증된 IMU 프레임, `/robotN/wheel_states`는 관절 이름으로
식별한다. 상대 토픽 `wheel/odom`에서 odom/base_link를 사용하고, EKF의
`odometry/filtered` 및 odom→base_link와 AMCL의 map→odom을 유지한다.
GT 주행 odom 및 TF publisher는 센서 모드에서 중복 발행하지 않도록 연결한다.
각 센서의 fresh sample, EKF, TF를 모두 확인한 후 주행을 허용한다.

## 검증 및 한계

- `STATIC_CHECKED` USD geometry run `73527c83`. 측정 원본은
  `experiments/sensor_input/run_20261212T165053370535Z_jeong-xps_sensor_input_73527c83/usd_geometry.json`에 있다.
- `CPU_TESTED / SYNTHETIC` 최종 회귀 run `addc3560`. 45 passed,
  Python compile 및 diff check 통과.
- Jazzy Launch 및 합성 EKF 결과와 실패 비교는
  [실험 비교](../../experiments/sensor_input/comparison_report.md)에 있다.
- `GPU_VALIDATION_PENDING` 물리 센서, 네 로봇의 생성/리스폰, frame과 gravity
  부호, runtime Articulation DOF, 실제 시간 정렬, 발행률, 지연, covariance,
  effort, slip 및 Nav2/MoveTo 연동은 NOT TESTED이다. 실측 지표는 null이다.
  GPU에서는 정지, ±전진, ±횡이동, CW/CCW, 복합 이동 순으로 물리 입력과 GT
  비교를 기록한다. EKF를 포함한 스택 재기동과 readiness도 확인한다.

## 변경 파일

- `isaacpjt/repair_shop/sensor_input.py`
- `isaacpjt/repair_shop/test/test_sensor_input.py`
- `isaacpjt/repair_shop/tools/inspect_navigation_usd.py`
- `isaacpjt/repair_shop/tools/check_sensor_ekf.py`
- `repair_navigation/repair_navigation/wheel_odometry.py`
- `repair_navigation/params/ekf_sensor.yaml`
- `docs/SENSOR_INPUT_CONTRACT.md`, `HANDOFF_SENSOR.md`, `experiments/sensor_input/`

Isaac 런타임 계약은 NVIDIA 공식 5.1 문서의 물리 IMU 인터페이스와
Articulation tensor API를 참조했다. [IMU](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_physics_imu.html), [Articulation](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.experimental.prims/docs/index.html).

최종 ROS 런타임 run `36ae4354`는 PASS다. Wheel Odometry 초기화와
Launch YAML 전달을 파라미터 서비스에서 확인한 후 합성 입력을 보냈다.
동일한 `launch_ros.actions.Node` 파라미터 전달 방식으로 격리했고
`robot.launch.py` 전체 스택은 실행하지 않았다. 도메인 157 및 LOCALHOST에서
`experiments/sensor_input/run_20261212T170034364812Z_jeong-xps_sensor_input_36ae4354/commands.sh`의
명령을 실행해 재현한다. 자세한 샘플과 결과는 같은 경로의
`report.md`, `measurements.csv`, `figures/`에 있다.

## 후속 작업 · 기구학 진단 및 복구

### 실제 USD에서 확정한 기하

저장 장면의 root layer에는 sublayer가 없다. 바퀴 `visuals`는 같은 레이어의
`/Flattened_Prototype_29`, `_15`, `_45`, `_6`을 FL/FR/RL/RR 순으로
참조한다. 각 휠의 instance proxy visual mesh 정점 최대 반경은 **0.0762 m**,
`/World/robot1/Rollers/<joint>_00..11/Collider`의 convex hull 입력 mesh
정점 최대 반경은 **0.0759 m**다. 휠 로컬 좌표계에서 +Y 회전축을 기준으로
`max(sqrt(x² + z²)) × metersPerUnit`을 계산했다. 관절 원점, 회전축, 중심 간
거리와 roller 방향은 위의 저장 USD 조사와 일치한다.

`cmd_vel → [vx, vy, wz] → Wheel0..3 DotProduct → WheelSpeeds → Actuation`
배선을 확인했다. `A`의 각 행은 해당 `inputs:b`이며 단위는
`[(rad/s)/(m/s), (rad/s)/(m/s), (rad/s)/(rad/s)]`이다.
구동은 `q̇ = A·[vx,vy,wz]`, Wheel Odometry는 `A`의 pseudoinverse를
사용한다. 배선과 행 순서는 확인했지만 authored `inputs:b`가 비어 있어
실제 행 값, rank, 구동 부호, 유효 구름 반경은 **USD_PARAMETER_UNCONFIRMED**다.
기하 반경을 운영 설정에 넣지 않았다.

### GPU 현장 진단

저장 장면 정적 검사 명령은 다음과 같다. `--config <candidate.yaml>`를
붙이면 후보 YAML의 이름, 행렬 모양, 유한값, rank를 검사하고 구동 행을
조회할 수 있는 경우 순서를 맞춰 비교한다.

```bash
PYTHONPATH="$PWD/repair_navigation:/tmp/repair-sensor-usd" python3 \
  isaacpjt/repair_shop/tools/inspect_navigation_usd.py \
  isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd
```

GPU PC의 Isaac Script Editor에서 Play 후 주행 명령을 잠근 상태로 실행한다.
경로는 GPU PC checkout으로 바꾼다. 로봇마다 실제 graph 경로를 전달한다.

```python
import json
import sys
import omni.usd

repo = "/absolute/repair_project"
sys.path[:0] = [repo + "/isaacpjt/repair_shop/tools", repo + "/repair_navigation"]
from inspect_navigation_usd import inspect

result = inspect(omni.usd.get_context().get_stage(), "/World/Robot1ROS2", runtime=True)
print(json.dumps(result, indent=2, allow_nan=False))
```

진단은 read-only이며 운영 YAML을 쓰지 않는다. 런타임 DotProduct 값과
position/velocity를 읽는 경로는 **IMPLEMENTED**, 저장 USD 검사는
**STATIC_CHECKED**다. 후보가 나오면 먼저 정지, 전후·횡 이동, CW/CCW와 복합
이동 순으로 실제 관절 부호와 GT를 비교한다. 반경은 시각/충돌 mesh 수치와
구분해 바닥 접촉에서 검증한다. GPU 수치와 실측 rate/latency는 null이다.

### 비교 도구

같은 clock epoch의 GT, wheel odom, EKF, AMCL을 수집한다. Codex 2 현재
계약의 GT는 `/robotN/odom`이며 별도 비교 토픽을 사용하면 아래 옵션을 바꾼다.
출력은 공통 header 시간에서 첫 공통 pose를 일치시킨 상대 추적 오차다.
AMCL의 절대 지도 정확도는 별도 측정이 필요하다. 주기는 header 간격으로,
수신 age는 콜백에서 읽은 sim time과 stamp의 차이로 집계한다. 시퀀스가
없어 누락 개수는 계산하지 않으며 최대 gap과 유효 수신 개수를 기록한다.

```bash
PYTHONPATH="$PWD/repair_navigation" python3 -m repair_navigation.tools.odom_compare \
  --namespace robot1 --ground-truth-topic /robot1/odom --duration 60 \
  --output /tmp/robot1_odom_comparison.csv --plot /tmp/robot1_odom_comparison.png
```

Codex 2는 [연결 계약](../SENSOR_INPUT_CONTRACT.md)의 readiness와 reset
절차를 통합한다. Codex 3은 `experiments/sensor_recovery/`의 실제 Jazzy
합성 결과를 참조한다. GPU에서 4대 EKF/TF edge와 GT 토픽 분리, AMCL 리셋,
관제·Nav2 연동을 검증한다. 관련 Launch와 run_sim.py는 변경하지 않았다.

### 후속 검증 및 커밋

[실험 비교](../../experiments/sensor_recovery/comparison_report.md)의 최종 Run은
`run_20261212T171518583776Z_jeong-xps_sensor_recovery_3255194f`다.
동일 디렉터리의 `commands.sh`로 재현한다. Python 52개, 실제 ROS 4개
Wheel Odometry namespace, 합성 twist 32건, 이상 샘플 9건 차단이 통과했다.
EKF는 단일 namespace에서 실제 Empty reset 호출 뒤 프로세스 재시작 없이
복귀했다. Launch 종료 중 일부 프로세스는 SIGTERM으로 종료됐다.
GPU 실측 수치는 null이며 4대 EKF/TF, GT live 비교, IMU 물리 초기화·재생성은
NOT TESTED다.

후속 수정 파일과 소스 커밋은 다음과 같다.

- `5956d1d` — `isaacpjt/repair_shop/tools/inspect_navigation_usd.py`
- `4d32d18` — `sensor_input.py`, `test_sensor_input.py`, `check_sensor_ekf.py`,
  `check_wheel_recovery.py`, `wheel_odometry.py`, `wheel_kinematics.yaml`
- `3e2ee87` — `repair_navigation/repair_navigation/tools/odom_compare.py`,
  `repair_navigation/test/test_odom_compare.py`
