# 주행 통합 GPU 실측 절차 (agent/nav-integration)

> **기록 문서 (12/15 이전 기준).** 장소 이름 · 좌표 · 실행 명령이 지금과 다를 수 있다. 현재 실행은 [SETUP](SETUP.md) · 구현 · 검증 상태는 [로드맵](ROADMAP.md#지금까지) · 장소는 [OPS_CONFIG](OPS_CONFIG.md).

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

사전 점검·실행 조합표는 [GPU_BRINGUP_CHECKLIST.md](GPU_BRINGUP_CHECKLIST.md), 센서 차단·정차는 [NAV_GPU_QA.md](NAV_GPU_QA.md),
센서 계약은 [SENSOR_INPUT_CONTRACT.md](SENSOR_INPUT_CONTRACT.md)를 따른다. 이 문서는 통합에서 **추가·변경된 부분**만 다룬다.

## 1. 순서 (A/B 우선, C–F는 USD 계수 확정 후)
1. **GT 2대** `robots:=robot1,robot2 sensor_odom:=false` → 개별 MoveTo, 동시 MoveTo, 정차 판정(10 cm/3°, 1 s 내 1 cm/1°).
2. **GT 4대 스폰 + 2대 주행** (`--navigation-robots robot1,robot2`) → robot3/4는 `parked`.
3. **GT 4대 주행**.
4. 센서 계수 확정(§4) 후 **센서 1 → 2 → 4대**. 각 단계 전 `check_navigation_graph.py --sensor robotN`.
5. **시계 역행/EKF reset**(§2) 별도 Run.
6. GT vs 센서 비교: `ros2 run repair_navigation odom_compare --help`.

모든 실행은 `tools/experiment/record_run.py run`으로 감싼다 (Run ID, Git SHA, 로그 보존).
GT가 기본이며 `sensor_odom:=false`면 이번 변경은 동작에 영향이 없다 (EKF reset 클라이언트 미생성).

## 2. 시계 역행 → EKF reset (신규)
센서 모드 DriveGate는 `/clock` 역행 감지 시 `/<robot>/reset`(Empty)을 호출한다. 확인 항목:
- 로그 `Simulation clock reversed: requesting EKF reset` → `EKF reset acknowledged` 순서와 간격(wall s).
- ack 전 `Drive blocked: waiting for EKF reset`, 실패 `EKF reset timeout|service unavailable`. 이 동안 새 MoveTo는 거부, 활성 goal은 abort.
- ack 이후 `odometry/filtered`가 새 stamp로 재개되는 시간 (기록 대상, 현재 null), 복구 후 **이전 goal이 재개되지 않음**.
- Isaac Stop→Play 또는 `world.reset()`로 유발. `ros2 service call /robot1/reset std_srvs/srv/Empty` 수동 호출은 기능 점검용.
- 파라미터 `ekf_reset_timeout_sec`(기본 3.0). 실측 후 조정.

## 3. 측정·수집
```bash
python3 tools/experiment/record_run.py run --experiment nav_gpu --issue '#30' \
  --purpose '<목적>' --condition '<PhysX, GT|sensor, N robots>' --output /경로/실험저장소 \
  -- bash tools/experiment/capture_navigation_bag.sh 300 robot1 robot2
python3 tools/experiment/check_gpu_move_to.py robot1=<위치> robot2=<위치>   # EXPERIMENT_RUN_DIR 필요
python3 tools/experiment/check_drive_cutoff.py robot1 imu --freshness 0.35    # 별도 터미널에서 fault 주입
python3 tools/experiment/summarize_move_to_terminal.py --help
```
Isaac 터미널 로그, `nvidia-smi dmon -s um -d 1 > gpu.csv`, bag, Run 디렉터리를 함께 저장. 원본 긴 로그·bag은 Git에 넣지 않는다.

## 4. 실측 후 확정할 파라미터 (임의 설정 금지)
| 파라미터 | 현재 | 확정 방법 |
|---|---|---|
| `wheel_rate_matrix` (12값, FL/FR/RL/RR 순) | 빈 값 (launch가 거부) | Isaac Actuation 그래프의 DotProduct `inputs:b` 또는 구동 시험 |
| 유효 구름 반경 | USD 기하 0.0759–0.0762 m (**미확정**) | 직진 거리 대 휠 회전 |
| 휠 이름 순서 | `front_left/right, rear_left/right_wheel` | 런타임 Articulation DOF |
| IMU frame·분산 / wheel covariance | 자리표시자 | GT 비교 후 |
| `sensor_freshness_sec` | 0.35 | 실제 발행률·지연 |
| `ekf_reset_timeout_sec` | 3.0 | reset 응답 시간 |
| 정차 판정, Collision Monitor 정지 | 기존값 | 2대 동시 MoveTo |

## 5. 복구 절차
- **DriveGate 차단 지속**: `ros2 topic echo /robotN/drive_mode`(heartbeat, `sensor|ground_truth|parked`), 로그의 `Drive blocked:` 사유 확인 → 사유별 조치(센서 토픽, TF, mode 불일치는 Isaac/ROS 모드 정렬 후 양쪽 재기동).
- **EKF reset 실패**: `ros2 service list | grep reset`, EKF 노드 생존 확인 → 수동 `ros2 service call` → 계속 실패하면 해당 robot.launch만 재기동 (다른 로봇 영향 없음).
- **센서 모드 중단**: ROS를 `sensor_odom:=false`, Isaac을 `--sensor-odom` 없이 재기동하면 GT로 복귀.
- **TF 중복**: `check_navigation_graph.py --sensor`가 odom→base_link 다중 발행자를 보고하면 Isaac 장면의 GT TF publisher를 확인.
- 각 실패 Run은 삭제하지 말고 원인과 함께 보존한다.

## 현장 robot1 초기 센서 설정

GPU Play에서 robot1/2의 실제 wheel joint 순서와 동일한 rank 3 구동 행렬을 확인했다. robot1 입력과 wheel YAML의 초기값은 아래 경로에 보존한다. IMU 분산은 실제 Isaac 정지 데이터 180개(2.983 sim s)에서 계산했으며 유효 구름 반경과 covariance는 INITIAL / UNCALIBRATED다.

- Isaac: isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml
- ROS: robotics/repair_navigation/params/robot1_wheel_kinematics_initial.yaml

위 두 파일의 절대경로를 각각 Isaac의 --sensor-config 및 ROS의 wheel_kinematics_file에 지정한다. 정지 상태에서 실제 Isaac IMU·JointState, Wheel Odometry, EKF 출력과 odom → base_link를 확인했다. 주행은 미검증이다. sensor_odom 기본값은 false이며 여러 대의 센서 설정은 별도로 확인해야 한다.

증거 Run: run_20261213T034359535933Z_IsaacSim16_pr31_gt4_isaac_e6fb6e73 (구동 행렬), run_20261213T034941960231Z_IsaacSim16_pr31_imu_rest_before_reset_850d9adf (초기 IMU 분산), run_20261213T035159342405Z_IsaacSim16_pr31_sensor_samples_3a08e450 (정지 센서 체인). 원시 로그는 GPU 노트북 로컬 보존본에서 Run ID로 조회한다.
