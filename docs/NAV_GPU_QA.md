# PR #30 GPU 정차 및 센서 차단 검증

> **기록 문서 (12/15 이전 기준).** 장소 이름 · 좌표 · 실행 명령이 지금과 다를 수 있다. 현재 실행은 [SETUP](SETUP.md) · 구현 · 검증 상태는 [로드맵](ROADMAP.md#지금까지) · 장소는 [OPS_CONFIG](OPS_CONFIG.md).

> 이 문서는 통합 이전의 진행·검증 기록이다. 현재 상태는 [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)를 참고한다.

Phase A는 PhysX·Ground Truth에서 robot1·2 각각 및 동시 주행이다. Phase B는 Isaac 4대, Nav2 2대와 기존 FSM이다. 같은 목표·시작 pose·map·SHA를 기록하고 A/B부터 검증한다. C–E는 센서 1→2→4대, F는 odom_compare를 통한 GT·wheel·EKF·AMCL 비교다. 미검증 Yield 플래그는 false다.

## GPU 실행

GPU PC에서 실험 전용 ROS 도메인과 해당 install overlay를 적용한다. 터미널별 실행 예시다. 멀티 PC는 팀의 DDS 구성에 맞춘다.

```bash
# Isaac 터미널. Phase B에서는 마지막 목록에 robot3,robot4를 추가한다.
isaacpjt/repair_shop/run_isaac.sh --headless --physics-lidar --robots robot1,robot2
# ROS 터미널. /clock, scan, odom 확인 후 A/B 모두 2대 Nav2 실행.
ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2 sensor_odom:=false
# 관제 터미널. 네 대 표시를 유지할 때 robots는 공통 YAML 전체를 사용한다.
ros2 launch repair_bringup pc_b.launch.py gui:=true db_path:=/absolute/test.sqlite
ros2 launch repair_bringup pc_c.launch.py
```

개별 목표 접근 및 경로 간섭 여부를 확인한 후 동시 시험을 한다. bag 수집과 goal 송신은 별도 터미널에서 실행한다.

```bash
python3 tools/experiment/record_run.py run --experiment nav_gpu --issue '#30' \
  --purpose 'GT PhysX 동시 토픽' --condition '2 robots' --output /absolute/run-store \
  -- bash tools/experiment/capture_navigation_bag.sh 330 robot1 robot2

python3 tools/experiment/record_run.py run --experiment nav_gpu --issue '#30' \
  --purpose '동시 MoveTo 반환' --condition 'GT PhysX 2 robots' --output /absolute/run-store \
  -- python3 tools/experiment/check_gpu_move_to.py robot1=lift_1_wait robot2=lift_2_wait

python3 tools/experiment/summarize_move_to_terminal.py /absolute/robot1-single-goal.log
```

두 Run ID와 MoveTo UUID를 연결하고 Isaac/Nav2 원본 로그를 보존한다. MoveTo의 feedback 메시지는 비어 있다. 수집기는 Nav2 feedback/status, 양쪽 Action 상태, 센서·TF와 cmd_vel 체인을 기록한다. 상세 Nav2 결과는 서버 로그와 활성화된 경우의 introspection 이벤트를 함께 확보한다. Collision Monitor 상태 토픽 미발행은 null로 기록하고 lifecycle, scan 및 명령 체인을 증거로 사용한다. GT odom 좌표와 map을 초기 정렬하여 비교한다. 별도 GT 토픽이 있으면 bag 끝에 -- 뒤에 추가한다.

| 관측 상황 | 분류 근거 |
|---|---|
| 목적지 미도달 | Nav2 최종 상태와 목표 대비 궤적 간 거리를 함께 확인한다. |
| XY 오차 초과 | 평가 시점 map→base_link XY의 목표 오차가 0.10 m 초과. |
| 방향 오차 초과 | ±π로 정규화한 yaw 오차가 3° 초과. |
| 속도 기준 미충족 | filtered odom 평면 선속도 0.03 m/s 또는 yaw rate 0.06 rad/s 초과. |
| 정차 유지 미충족 | 연속 sim 1초, map 및 odom drift 0.01 m/1° 이하 조건 확인. 최종 표본만 있으면 지속 시간은 null. |
| 측위·시간 문제 | AMCL과 map→odom→base_link, scan/odom stamp, 수신 wall age 및 /clock 진행을 대조. 정차 코드 TF/odom 제한은 0.35초. |
| Action 결과 전달 문제 | 동일 UUID의 서버 종결 상태는 존재하나 client 결과가 없는 경우. 서버 abort/timeout과 구분. |

통과는 정차 조건 만족과 MoveTo SUCCEEDED/success=true를 둘 다 요구한다. 기존 접근 240초, 정차 기본 16초는 wall time이다. 후보 실효값을 기록한다. 로그 분석기는 3자리 반올림의 경계값을 확정 초과로 분류하지 않는다.

## 센서 단절

Isaac의 --sensor-odom --sensor-config와 ROS의 pc_a.launch.py sensor_odom:=true wheel_kinematics_file을 쌍으로 사용한다. 검증한 USD 계수와 IMU frame으로 1→2→4대에서 확인한다. /clock, drive_mode, imu, wheel_states, wheel/odom, odometry/filtered와 map/odom/base_link를 관찰한다.

1. Isaac 구동이 없는 bench에서 먼저 실행한다. 실제 명령을 받는 구독과 최종 토픽의 유일한 발행자는 ros2 topic info --verbose로 확인한다. bag에서 cmd_vel_nav → cmd_vel_smoothed → cmd_vel_monitored → cmd_vel을 추적한다.
2. record_run으로 check_drive_cutoff.py robot1 imu --freshness 0.35 --observe 2를 실행한다. freshness는 후보 실효값과 맞춘다. Armed 뒤에 단일 입력만 끊고 /clock과 나머지 입력은 유지한다. 관측이 끝날 때까지 입력을 복구하지 않는다. wheel_states도 별도 Run으로 시험한다.
3. 단절 기한 후 비영점 upstream이 계속되는데 최종 출력이 지정 관측 구간 내 지속적으로 영점이어야 한다. 단발성 영점, upstream 정지, 표본 누락은 INCONCLUSIVE. 구동 목표 abort, 중복 발행자 부재, 건강한 입력과 신규 goal에서의 복구를 별도로 확인한다.
4. GPU에서 위 경로와 본체·바퀴 정지를 확인한다. 입력 age는 wall, 실제 정지 지표는 sim/물리 timebase를 기록한다. 수신은 계속되지만 stamp가 오래된 조건, /clock 정지 및 reset도 분리한다. 허용치를 변경하지 않는다.
