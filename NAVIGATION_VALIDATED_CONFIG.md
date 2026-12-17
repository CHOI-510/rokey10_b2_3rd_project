# 주행 통합 검증 기준 구성

## 적용 범위

사용자가 실제 주행을 확인한 robot1 단독 구성이다. 브랜치는 `feat-sensor-validation`, ROS 2 도메인은 138이며 `rmw_fastrtps_cpp`, 저장소의 `fastdds_whitelist.xml`, `~/3rd_project_ws/install_v2` overlay를 사용한다.

기준은 `robotics/repair_navigation/params/nav2_validated_forward.yaml`과 전용 실행 스크립트다. main의 기본 `nav2_params.yaml` 사용 시 기존 회피 성능에 문제가 있었다. Git 병합 이력의 최종 정리는 아직 완료되지 않았다.

기존에 성공한 기능과 파라미터는 임의 변경 없이 통합한다.

## 실행 명령과 구성

프로젝트 루트에서 별도 터미널을 사용한다.

```bash
cd ~/3rd_project_ws/src/repair_project
./tools/navigation/run_validated_isaac.sh
```

```bash
cd ~/3rd_project_ws/src/repair_project
./tools/navigation/run_validated_nav2.sh
```

- Isaac 스크립트는 robot1, PhysX LiDAR, 센서 오도메트리, 전방 RGB-D와 자동 Play를 켠다. 센서 입력은 `isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml`이며 CCTV는 끈다.
- Nav2 스크립트는 Jazzy와 `install_v2`를 소싱하고 센서 오도메트리, LiDAR ICP, Scan Refinement, Terminal Recovery, Local Escape, 전방 비전과 Vision Slowdown을 활성화한다. `use_sim_time=true`, `require_sim_mode=true`, 센서 신선도 0.35초, `encounter_yield=false`다.
- Nav2 설정은 `robotics/repair_navigation/params/nav2_validated_forward.yaml`, MoveTo 설정은 `tools/experiment/local_escape/final_20261216/move_to.yaml`이다. 휠 설정은 `robotics/repair_navigation/params/robot1_wheel_kinematics_lidar_icp.yaml`이다.
- YOLO 가중치는 스크립트상 `~/robot_models/navigation/yolo11n.pt`다. 이 파일이 추가 학습 체크포인트와 동일한지는 문서 작성 시 확인하지 않았다. Nav2 YAML, MoveTo YAML, 가중치가 없으면 스크립트가 종료된다.

## 센서와 위치 추정

LiDAR ICP Odometry, Wheel Odometry, IMU를 EKF로 융합하고 AMCL로 전역 위치를 추정한다. TF는 `map → odom → base_link`를 사용한다. AMCL은 OmniMotionModel과 likelihood_field를 사용하며 입자 수 800~2,500, 최대 빔 135개, `sigma_hit=0.085`, TF 허용 시간 0.35초다. YAML 초기 자세는 `(-8.5, -8.4, 1.570796)`이며 launch가 적용한 실제 초기 자세와 구분한다.

실제 실행 중 측정된 `map → base_link` TF는 x=-8.500m, y=-8.000m, yaw=1.573rad다. 이는 위치 추정 TF 측정값이며 YAML 초기 자세 및 별도로 평가하는 실제 GT 위치와 구분한다.

휠 순서는 front-left, front-right, rear-left, rear-right다. `prefer_position_deltas=true`, 횡이동 행렬 항은 ±18.331이다.

## Nav2 주요 설정

| 항목 | 검증 구성 |
| --- | --- |
| 경로 계획 | Navfn A*, unknown 통과 금지 |
| 제어 | MPPI Omni, 20Hz, model_dt 0.05초, 48 steps, batch 1,000, iteration 1 |
| 속도 | vx 최대 0.8·최소 -0.4, vy 최대 0.6m/s, wz 최대 1.5rad/s |
| MPPI 가속도 | x·y 최대 1.0·최소 -1.2m/s², 각가속도 최대 3.0rad/s² |
| 경로·샘플 | prune_distance 2.5m, temperature 0.2, 속도 표준편차 x/y 0.25, yaw 0.6 |
| Goal checker | 위치 0.055m, yaw 0.1rad, 정지 속도 0.03m/s·0.06rad/s |
| Local / Global Costmap | 각각 odom·map, 0.05m/cell. Local 6×6m, 갱신 8Hz. Global 갱신 3Hz |
| footprint | x ±0.52m, y ±0.42m |
| 양쪽 장애물 계층 | 최소 거리 0.15m, 최대 8m, 최대 높이 2.0m, raytrace 최대 10m |
| 양쪽 Inflation | 반경 1.0m, cost scaling factor 2.5 |
| 속도 평활화 | 40Hz OPEN_LOOP, x [-0.4, 0.8], y [-0.6, 0.6] m/s, yaw ±1.5rad/s |
| Behavior 회전 | 최대 0.4, 최소 0.05rad/s, 가속도 0.75rad/s² |

정밀 정차 인수 기준은 GT 위치 10cm, 방향 3° 이내를 1 시뮬레이션 초 연속 유지하는 것이다. Nav2 goal checker의 위 수치와 별도로 평가한다.

## 정면 주행 Critic

기존 성공 설정에 다음 두 Critic만 추가했다. 기존 Constraint, Cost, Goal, GoalAngle, PathAlign, PathFollow Critic은 유지한다.

| Critic | 설정 |
| --- | --- |
| PathAngleCritic | enabled true, cost_power 1, cost_weight 2.2, offset_from_furthest 8, threshold_to_consider 1.0, max_angle_to_furthest 0.25, mode 0 |
| PreferForwardCritic | enabled true, cost_power 1, cost_weight 2.0, threshold_to_consider 1.0 |

일반 주행에서는 정면 방향을 우선한다. Local Escape 및 정밀 정차의 횡이동·후진은 유지한다.

두 Critic은 궤적에 비용을 부여해 방향을 우선하는 방식이며 차체 방향을 강제로 고정하지 않는다.

## 안전 제어와 보조 감속

일반 속도 명령은 Nav2 평활화 후 Collision Monitor를 거쳐 `cmd_vel_monitored`로 전달되고 Drive Gate를 통해 최종 `cmd_vel`로 나간다. 실제 실행에서 최종 `cmd_vel` 발행자는 `move_to_server` 하나였고 Drive Gate ready는 True였다. Collision Monitor 상태 토픽은 `collision_monitor_state`다. YAML 자체의 출력 기본값은 `cmd_vel`이므로 launch가 적용한 실제 연결을 기준으로 한다.

Collision Monitor Stop 영역은 `[[0.66,0.50],[0.66,-0.50],[-0.56,-0.50],[-0.56,0.50]]`m, 최소 감지점 3개, scan source timeout 0.35초다. Local Escape는 별도 Collision Monitor를 거쳐 Drive Gate의 제어권과 허가를 확인한다. 돌발 장애물 대응은 안전 정지, 안전 공간 판단, 횡이동 또는 후진, 경로 확보와 주행 재개 순서다.

Local Escape에서 사용하는 `isolated_escape_body_bounds`는 `[-0.46625378727912903, -0.3965823450766484, 0.46625378727912903, 0.39658234593505254]`m다.

### 이탈 전용 Collision Monitor

`robotics/repair_navigation/params/escape_collision_monitor.yaml`의 `EscapeStop`은 holonomic `velocity_polygon`이며 `stop`, 최소 감지점 1개를 사용한다. 좌표는 `base_link` 기준 m, 방향과 각속도는 rad 및 rad/s, 선속도는 m/s다.

| 방향 | 보호 영역 꼭짓점 | 선속도 범위 | 각속도 범위 | 이동 방향 범위 |
| --- | --- | --- | --- | --- |
| left | `[[0.56,0.56],[0.56,-0.50],[-0.56,-0.50],[-0.56,0.56]]` | 0.099~0.101 | 0~0 | 1.56~1.58 |
| right | `[[0.56,0.50],[0.56,-0.56],[-0.56,-0.56],[-0.56,0.50]]` | 0.099~0.101 | 0~0 | -1.58~-1.56 |
| reverse | `[[0.56,0.50],[0.56,-0.50],[-0.72,-0.50],[-0.72,0.50]]` | 0.099~0.101 | 0~0 | 3.13부터 -3.13까지 각도 경계 통과 |
| fallback | `[[0.66,0.56],[0.66,-0.56],[-0.72,-0.56],[-0.72,0.56]]` | 0~5.0 | -5.0~5.0 | -π~π |

입력은 `cmd_vel_escape`, 출력은 `cmd_vel_escape_monitored`, 상태는 `escape_collision_monitor_state`다. 관측은 상대 토픽 `scan`을 사용한다. 기준 프레임은 `base_link`·`odom`, source timeout은 0.35초, transform tolerance는 0.2초다.

D455 RGB-D와 YOLO 사람·자동차 검출을 사용하며 차체 기준 1.5m 이내에 유효하게 인식된 객체에 대해 50% 보조 감속을 설정한다. Collision Monitor와 Drive Gate의 안전 정지는 우선한다.

## main 기본 Nav2 설정과의 차이

다음은 현재 YAML 파일 값 비교다. launch가 적용하는 네임스페이스와 실제 노드 파라미터는 실행 시 확인한다.

| 항목 | main 기본 `nav2_params.yaml` | 검증 구성 |
| --- | --- | --- |
| 양쪽 obstacle 최소 거리 | 0.8m | 0.15m |
| 양쪽 Inflation 반경 / scaling | 0.75m / 3.2 | 1.0m / 2.5 |
| 양쪽 최대 장애물 높이 | YAML에 별도 지정 없음 | 2.0m |
| MPPI vx 최대·최소 / vy 최대 / wz 최대 | 1.4 / -0.6 / 0.9 / 2.0 | 0.8 / -0.4 / 0.6 / 1.5 |
| MPPI x·y 가속 최대·최소 / 각가속 최대 | 1.6 / -1.8 / 3.5 | 1.0 / -1.2 / 3.0 |
| 평활기 최대 속도 x/y/yaw | [1.4, 0.9, 2.0] | [0.8, 0.6, 1.5] |
| 평활기 최소 속도 x/y/yaw | [-0.6, -0.9, -2.0] | [-0.4, -0.6, -1.5] |
| 평활기 최대 가속 / 감속 | [1.6, 1.6, 3.5] / [-1.8, -1.8, -3.5] | [1.0, 1.0, 3.0] / [-1.2, -1.2, -3.0] |
| Behavior 회전 최대 / 최소 / 가속도 | 0.85 / 0.08 / 1.4 | 0.4 / 0.05 / 0.75 |
| AMCL YAML 초기 x/y/yaw | -15.5 / -7.7 / 1.5707963267948966 | -8.5 / -8.4 / 1.570796 |
| Collision Monitor 상태 토픽 | YAML에 별도 지정 없음 | `collision_monitor_state` |
| 정면 주행 Critic | 두 항목 없음 | PathAngleCritic, PreferForwardCritic 추가 |

원거리 우회 성공 실험의 **Global Cost Scaling Factor는 1.875**였다. 현재 최종 구성의 Global Cost Scaling Factor **2.5**와 구분한다.

## 검증 상태

사용자가 기존 성공 Nav2 설정과 main의 `nav2_sensor_obstacle.yaml` 전체 비교에서 차이 0개, 신규 Critic을 제외한 기존 성공 설정 변경 0개를 확인했다. 실제 ROS 노드 파라미터와 TF 수신도 확인했다.

`tool_rack` 목표 `(4.8, -5.6, -1.571)`로 주행했으며 정면 주행의 정상 동작을 사용자가 육안으로 확인했다. 이번 통합 이후 **정밀 정차 GT 오차, 돌발 장애물 회피, 보조 감속 성능은 별도 재측정하지 않았다.**
