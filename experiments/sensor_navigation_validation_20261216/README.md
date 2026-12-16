# 센서 기반 주행 검증 인계

검증 기준은 `ad9b8a8`이다. Isaac Sim 5.1 Headless, ROS 2 Jazzy, unified, ROS_DOMAIN_ID=138, rmw_fastrtps_cpp를 사용했다. GT는 평가에만 사용했다.

## 조장 요청 1~8

| 번호 | 판정과 근거 |
|---|---|
| 1 | 완료. robot1 초기 Isaac 센서 YAML, 초기 및 보정 Wheel Odometry YAML의 관절 순서가 일치한다. |
| 2 | 완료. Isaac `--sensor-config`와 ROS `wheel_kinematics_file`을 명시했다. 기본 ROS 휠 YAML의 두 배열은 비어 있어 sensor_odom만 켜면 기동 가드가 차단한다. |
| 3 | 완료. Run `e6fb6e73`에서 FL/FR/RL/RR, 로컬 +Y 축, 축간 거리 0.638 m, 윤거 0.551 m, USD 충돌 형상 반경 0.0759 m, 행렬 rank 3을 확인했다. 런타임 부호는 전진 ++++, 횡이동 −++−, 회전 −+−+ 순이다. 검증 주행에는 기존 횡이동 ±18.331 및 각도 차분 우선 프로파일을 사용했다. 바닥 접촉 유효 반경은 미확정이다. |
| 4 | 해당 없음. 기존 12개 계수를 재사용했다. |
| 5 | 완료. 두 로봇의 개별 namespace에서 JointState, IMU, Wheel Odometry, EKF, map→odom→base_link를 수신했다. Run `3a09c9e3`. |
| 6 | 부분 확인. 방향별 합성 입력 기록 `b0e9517e`가 있다. 전후·좌우·제자리 회전을 분리한 Isaac GT 비교 세트 미확보. |
| 7 | 완료. Run `235740d7`에서 robot1 charge_B MoveTo status 4. 연속 1.033 sim s 최대 GT 오차 5.57 cm / 0.75°. 장애물 없는 단일 주행 1회다. |
| 8 | 부분 완료. 두 로봇 센서 기동은 성공했다. RMF 동시 이동 Run `47a75e16`은 두 로봇 모두 목표 미도달. 최신 고정 장애물 Run `3a09c9e3`에서 robot1은 Collision Monitor 정지 후 이탈하지 못해 시간 제한에 취소했다. 시험 장애물 접촉 보고 0건. 갑작스러운 장애물 및 공간 해제 후 재개는 미측정이다. |

전방 D455는 두 로봇의 파생 USD를 기존 세션 참조 방식으로 열어 정적 광축을 확인했다. 차체 +X 기준 둘 다 0.00°였다. Run `5fb4737b`. 런타임 ROS optical TF는 미측정이다.

- [기존 기구학 근거](../../docs/NAV_INTEGRATION_GPU.md)
- [USD 축·치수·반경 추출 근거](../../docs/archive/HANDOFF_SENSOR.md)
- [초기 Isaac 센서 입력](../../isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml)
- [초기 휠 행렬](../../repair_navigation/params/robot1_wheel_kinematics_initial.yaml) 및 [기존 보정 행렬](../../repair_navigation/params/robot1_wheel_kinematics_lateral_validation.yaml)
- [측정 요약](metrics.json)

## robot1 정상 실행 재현

저장소 루트에서 Jazzy 및 현재 소스로 빌드된 overlay를 로드한다. 아래 환경을 양쪽 터미널에 적용한다.

```bash
export ROS_DOMAIN_ID=138 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
```

```bash
bash isaacpjt/repair_shop/run_isaac.sh --headless --environment unified \
  --robots robot1 --play-on-start --physics-lidar --sensor-odom \
  --sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml \
  --/app/runLoops/main/rateLimitEnabled=true \
  --/app/runLoops/main/rateLimitFrequency=60
```

```bash
nav2_startup=$(mktemp --suffix=.yaml)
python3 - "$nav2_startup" <<'PY'
import sys
import yaml

with open('repair_navigation/params/nav2_params.yaml') as source:
    params = yaml.safe_load(source)
for name in ('global_costmap', 'local_costmap'):
    params[name][name]['ros__parameters']['initial_transform_timeout'] = 20.0
with open(sys.argv[1], 'w') as output:
    yaml.safe_dump(params, output)
PY
ros2 launch repair_bringup robot.launch.py ns:=robot1 fake_manip:=true \
  sensor_odom:=true nav2_params_file:="$nav2_startup" \
  wheel_kinematics_file:="$PWD/repair_navigation/params/robot1_wheel_kinematics_lateral_validation.yaml"
```

Nav2 활성화 후 독립 시험 세션에서 목표를 전송한다.

```bash
ros2 action send_goal /robot1/move_to repair_interfaces/action/MoveTo \
  "{x: -6.4, y: -6.0, yaw: 1.571, mode: ''}"
```

원본 로그와 실행 파일은 IsaacSim16 호스트의 `/tmp/repair-step02-physical.2DNg19`와 `/tmp/repair-camera-axis.Zm8LPX`에서 Run ID로 찾을 수 있다. 두 로봇 시험의 입력 YAML은 `dual-sensors.yaml`이다. 이전 RMF 원본은 실행 장비의 `~/repair-sync-backup-OmjNfD/experiments.tar`에 있다. 모두 호스트 로컬 경로이며 원본 접근은 실행 담당자에게 요청한다.
