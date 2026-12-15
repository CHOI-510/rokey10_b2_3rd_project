# Isaac Sim 센서 입력 연결 계약

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

`isaacpjt/repair_shop/sensor_input.py`의 `SensorInput`을 센서 모드에서만
로봇마다 생성한다. ROS 2 Bridge를 켜고 Kit를 업데이트한 후, 첫 Play/reset
전에 생성한다. 기존 Isaac 내부 ROS Python 환경을 사용한다.

```python
sensor = SensorInput(
    stage=stage, namespace=robot["name"], robot_prim=robot["prim"],
    articulation_root=verified_articulation_path,
    imu_parent=verified_rigid_body_path,
    imu_frame=verified_imu_frame,
    wheel_names=verified_wheel_names,
    angular_velocity_variance=verified_gyro_variances,
    linear_acceleration_variance=verified_accel_variances,
    publish_hz=30.0,
)
```

IMU prim은 부모 아래 `NavigationImu`에 생성한다. 부모 기준 위치와 회전은
단위 변환(identity)이다. 부모 좌표계와 `base_link`가 일치하는 것이 확인되면
`imu_frame="base_link"`를 전달한다. 별도 프레임을 사용하면 기존 로봇별
TF 채널에 고정 TF가 필요하다. 분산은 각각 rad²/s² 및 m²/s⁴ 단위의 양수
3개를 전달한다.

Play 중 매 physics step 이후 `sensor.step(world.current_time)`을 호출한다.
센서는 physics 주기에 측정하고, 발행 상한은 기본 30 Hz이다.
IMU는 센서 timestamp, 휠은 현재 physics timestamp를 사용한다. 동일 epoch의
`/clock`과 `use_sim_time:=true`를 사용한다. world reset 직후 `sensor.reset()`을
호출한다. 리스폰 시 기존 객체를 `close()`하고 새 prim으로 다시 생성한다.
공용 ROS context 및 Kit 종료는 호출자가 담당한다.

| 상대 토픽 | 메시지 | 프레임 | QoS |
|---|---|---|---|
| imu | sensor_msgs/Imu | 검증한 IMU 프레임 | reliable, volatile, depth 20 |
| wheel_states | sensor_msgs/JointState | 관절 이름으로 식별 | reliable, volatile, depth 20 |

관절 position/velocity는 rad/rad/s이다. 별도 팔 JointState는 기존 토픽을
사용한다. IMU는 orientation unavailable 표식을 사용한다. EKF는 yaw rate만
융합하며 가속도 융합과 중력 제거는 비활성 상태를 유지한다.

`sensor_odom:=false`에서는 기존 GT 주행을 유지한다. `true`에서는 로봇별
실측 설정을 Wheel Odometry와 센서에 동일하게 전달한다. `wheel/odom`과
`imu`를 EKF에 연결하고 기존 GT odom/TF 발행 중복을 제거한다.
AMCL은 map→odom, EKF는 odom→base_link를 소유한다. GT 비교는 별도 토픽을
사용한다. 센서 모드 주행 허용 조건에는 양쪽 센서의 최근 유효한 메시지,
EKF 출력 및 TF를 포함한다. EKF 출력 단독으로 readiness를 판정하면 센서
단절 후 예측 출력이 계속될 수 있다. 초기화 오류나 스트림 단절 시 기존
주행 제어 경로에서 활성화 차단 또는 정지가 필요하다.

## 저장 장면에서 확인한 입력

`environment_setting_robot1_nav_05.usd`의 robot1은
`/World/robot1/chassis_link`에 Articulation Root와 RigidBody API가 함께
있다. 복제 로봇은 실제 복제 결과의 대응 경로를 사용한다. 기존 그래프
`Actuation.inputs:jointNames` 순서는 `front_left_wheel`,
`front_right_wheel`, `rear_left_wheel`, `rear_right_wheel`이다.
`wheel_kinematics_file`의 행 순서도 이 이름 순서에 맞춰야 한다. YAML의
행렬 값 12개는 ROS double 배열로 전달한다.

장면의 Wheel0–3 DotProduct `inputs:b`에 USD 값 또는 연결이 없다.
Isaac에서 그래프를 로드한 후 실제 값과 `/clock` epoch를 확인한다.
`chassis_link`와 ROS `base_link`의 좌표계 일치도 확인한다. 이 확인과
안전 게이트 연결 전까지 운영 센서 설정은 비어 있다.

Codex 2는 Kit에서 `isaacsim.sensors.physics` 확장을 활성화하고
`simulation_app.update()` 후 모듈을 가져온다. 물리 IMU에서 중력을 포함해
읽으며 EKF는 각속도 Z만 사용한다. 휠은 Articulation의 위치·속도와
사용 가능한 경우 projected joint effort를 발행한다. 속도는 관절 위치의
랩어라운드 차분을 거치지 않는다.

Clock rewind 처리와 복구 순서는 아래에 있다. 센서의 `close()`는 physics를
멈춘 뒤 호출한다.

## Jazzy clock rewind 처리

Jazzy robot_localization 3.8.4에서 `reset_on_time_jump`를 유지한다.
합성 시험에서 자동 복귀가 이루어지지 않았고, 같은 EKF 프로세스의
`/<robot>/reset` (`std_srvs/srv/Empty`) 호출 뒤 새 epoch의 출력과 TF가
복구되었다. Codex 2에 요청할 연결 순서다.

1. 주행 허용을 내리고 활성 이동을 취소·정지한다. 이전 epoch의 센서 발행을
   멈추고 구독 큐의 이전 샘플이 처리되도록 한다. 이전 GT 비교 수집도 종료한다.
2. world 및 센서 상태를 reset하고 새 `/clock`이 각 노드에 도달했는지
   확인한다. Wheel Odometry는 ROS clock jump에서 pose, stamp와 position
   baseline을 재설정한다. `SensorInput.reset()`은 로봇의 새 물리 핸들을
   다음 읽기에서 다시 가져온다.
3. 새 입력을 허용하기 전에 `ros2 service call /robotN/reset std_srvs/srv/Empty '{}'`
   응답을 기다린다. 서비스가 없거나 새 epoch의 EKF/TF가 나오지 않으면 해당
   로봇 EKF를 재기동한다. 서비스 호출은 합성 ROS에서 확인했고 현장 타이밍과
   이전 큐 차단은 GPU 검증이 필요하다.
4. 실제 스폰 위치로 AMCL 초기 위치를 다시 설정하고 새 map→odom을 확인한다.
   TF buffer와 Nav2 lifecycle은 ROS time에 맞춰 재확인하고 필요하면 재기동한다.
   양 센서, EKF, TF와 drive_mode 세션의 readiness가 모두 새 epoch에서
   유효할 때만 주행을 재허용한다.

센서 어댑터는 IMU/encoder가 실패하면 해당 스트림에서 메시지를 송신하지
않는다. `drive_mode` 프로세스 heartbeat가 센서 샘플을 대체할 수 없다.
Wheel Odometry는 이상 JointState를 거절하고 적분 기준을 끊는다. 중복/역행
샘플은 ROS clock epoch를 바꾸지 않는다. 합성 시각에서는 활성 clock보다
`max_dt` 이상 벗어난 샘플도 거절한다. 기본 YAML의 `max_dt=0.35 s`는
bringup 기본 freshness와 일치한다. 긴 단절 또는 입력 오류 뒤 첫 신뢰 가능한
속도를 발행하되 pose 적분은 다음 연속 샘플에서 재개한다. Position만 있는
경우 복구 첫 샘플은 기준으로만 사용한다. 동일 epoch에서 로봇을 재생성하면
기존 세션을 중지하고 센서 객체를 교체하며, Wheel Odometry 및 EKF/AMCL
상태도 새 물리 엔티티에 맞춰 초기화한다.

## 주행 카메라 창구 (nav_cam) — 최종 운영 시나리오

| 상대 토픽 | 메시지 | 프레임 |
|---|---|---|
| nav_cam/rgb | sensor_msgs/Image | `nav_camera_optical_frame` (전방 장착) |
| nav_cam/depth | sensor_msgs/Image | 같음 |
| nav_cam/camera_info | sensor_msgs/CameraInfo | 같음 |

이름은 `names.py` 의 `NAV_CAM_*`. 장착(상엽)·회피(우현)는 실행부 담당이며 관제는 토픽 발행자가 보이면
capabilities `sensor.nav_camera` 를 활성으로 표시할 뿐 회피 로직을 두지 않는다. 화면(GUI·웹)은 MOVING 일 때만 구독한다.
