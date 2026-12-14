# Issue #22 리프트 및 로봇 통합 검증

## 측정 결과

| 가설 | 실측 | 판정 |
|---|---|---|
| A. 물리 동작 | target 0.45 m에서 lift_1 약 0 m, lift_2 약 0.0016 m 이동 | 초기 구성의 물리 구동 저해 |
| B. 위치 조회 | 두 강체 PhysX 조회 성공, USD z와 일치. 리프트에는 articulation root 없음 | 이 재현에서 timeout 원인은 위치 폴백이 아니었다. 완료 판정은 두 PhysX 앵커의 조인트 축 투영으로 변경 |
| C. 스케일 | 원본·통합 stage 각각 1 m/unit, 두 강체 scale (1,1,1), 축 Z, limit 0–0.45 m | 이번 재현에서 불일치 없음 |
| D. 시간 | 1/240 s physics dt, 기준 실행 약 40 wall s 동안 15,352 step | 시뮬레이션 지연으로 인한 timeout 아님 |
| E. 접촉·드라이브 | lift_2 패드가 Car2에 접촉. lift_1 Sonata가 패드와 고정 본체에 접촉. 고정 본체 접촉 필터 후 기존 강성에서 q 약 0.407 m | Car2를 세션에서 비활성화하고, Sonata 고정 본체 접촉과 패드 접촉을 분리. 하중에서 기존 1 cm 오차를 달성하도록 강성과 움직임 속도 조정 |

![수정 전후 물리 측정](lift_comparison.png)

기준 상승 2건은 모두 timeout. 수정 후 단독·동시, 반복 상승·하강 및 정지 후 복구 9건은 `ok`. 차량은 약 0.445 m 상승했다. 정지 명령은 0.1385 m에서 `fail stopped`로 확인했다. 비교의 공통 조건은 GPU B, robot1, 두 리프트, DDS 138, 목표 0.45 m다. 테스트 명령은 수정 후에 하강·정지를 추가했다.

원본 USD의 조인트·drive·강체 설정은 직접 비교했다. 원본 단독 실행 계측은 PhysX tensor handle 초기화 오류로 유효한 승강 표본을 얻지 못했다. 통합 장면에서 실제 PhysX 위치·표준 ROS String 결과를 검증했다. headless 실행으로 화면 캡처는 없다.

## 로봇 복제

기본 구성은 robot2 추가 직후 리프트 없이 메모리 오류가 재현됐다. 손목 경로는 합성 USD에서 실제로 존재했고 Fabric에서는 경로 경고가 났다. clone 그래프의 스캔·odometry·cmd_vel 목적지는 robot2용 prim으로 확인했다. 인스턴스 해제, 그래프 초기 지연은 기본 렌더링 크래시를 해소하지 못했다.

Fabric Scene Delegate를 끈 진단에서는 12.02초 동안 두 odometry와 TF가 들어왔고 robot1과 robot2가 자기 cmd_vel에 반응했다. 두 scan은 수신되지 않았다. 이 실행에서는 clone Clock의 USD prim은 비활성이었지만 ROS에서 두 노드가 각각 발행했다. 진단 실행은 필수 5분 통합과 별개다.

## 재현

GPU PC에서 Isaac에만 별도 터미널을 사용한다. 기존 overlay가 다른 작업을 가리키면 새 overlay를 한 번 빌드한 뒤 각 ROS 터미널에서 같은 overlay를 source한다.

```bash
ROS_DOMAIN_ID=138 isaacpjt/repair_shop/run_isaac.sh --robots robot1
```

이 문서가 기록한 물리 및 DB 검증은 robot1에 해당한다. 별도 ROS 터미널부터 아래 환경을 적용한다. `setup_env.sh`를 썼다면 그 뒤에 DOMAIN을 export한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/3rd_project_ws/install/setup.bash
export ROS_DOMAIN_ID=138 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
ros2 launch repair_bringup pc_a.launch.py robots:=robot1
ros2 launch repair_bringup pc_c.launch.py use_fake:=true
ros2 launch repair_equipment fake_equipment.launch.py real:=lift_1,lift_2
ros2 launch repair_bringup pc_b.launch.py robots:=robot1 gui:=false web:=true db_path:=/tmp/lift_test.db
ros2 run repair_control cli equip lift_1 raise
ros2 run repair_database db_report --db /tmp/lift_test.db
```

각 launch는 별도 터미널에서 실행한다. 장비 YAML에서 lift_1은 Sonata 탑재, lift_2는 Car2 placeholder 비활성화가 기준이다.

[기준 실행](run_001_baseline/report.md) · [수정 후 직접 제어](run_002_after_fix/report.md) · [관제·DB 검증](run_003_control_bridge/report.md) · [pytest](pytest.log)

## 2026-12-13 초기 자세 수정

`fix-22-lift-car-contact`에서 저장된 조인트 q만큼 캐리지와 차량을 Play 전에
함께 q=0으로 옮기고, 적재 리프트 속도를 0.08 m/s, 감쇠를 160,000으로 조정했다.
무부하 lift_2는 기존 속도 0.18 m/s를 유지한다. 오프라인 USD 검사에서 두
리프트 q=0, 패드 높이 편차 0, proxy 간격 0.008 m, lift_1 속도 0.08 m/s를
확인했다. `py_compile` 및 `./test.sh`(106 passed)도 PASS. 통합 장면에는
리프트 위 차량 XY 투영 영역에 천장/상부 Gprim이 없었다. GPU 물리·실제 천장·ROS/GUI는
NOT TESTED. 기록: [오프라인 USD 검사](run_20261213T063007630170Z_IsaacSim01_issue_022_lift_integration_bb97ab42/report.md) ·
[회귀 검사](run_20261213T063013451380Z_IsaacSim01_issue_022_lift_integration_6d5ae28c/report.md).

## 2026-12-13 지상 하강 및 천장 여유

통합 장면 바닥은 z=0이다. 차량 타이어 바닥이 지상에 오도록 계산한 하강 목표는
q=-0.9438 m이며, 바퀴 시작 여유는 0.008 m이다. 최고 q를 0.20 m로 낮춰
차량 지붕 최고점은 z=2.635 m로 계산됐다. 적재 리프트 속도는 0.12 m/s,
무부하 lift_2는 0.18 m/s다. 오프라인 USD 검사와 `./test.sh` 106개 통과.
PhysX 승강·지상 접촉·실제 천장 충돌·ROS/GUI는 NOT TESTED. 기록:
[USD 계측](run_20261213T070112866353Z_IsaacSim01_issue_022_lift_integration_8dfb4c8b/report.md) ·
[회귀 검사](run_20261213T070118951012Z_IsaacSim01_issue_022_lift_integration_9bfee50f/report.md).

### 로컬 물리 LiDAR 검증 구성

기본 RTX 렌더 경로에서 복제 충돌이 남아 있어, 별도 실행 옵션에서 USD
Scene Delegate와 기존 RTX 스캔 그래프 대신 실제 PhysX 충돌 장면의
평면 스캔을 사용했다. 기존 ROS 토픽 및 `laser` 프레임을 이용한다.
360개 빔, 0.15–20 m, 시뮬레이션 시간 기준 10 Hz이며 시각 재질 대신
충돌 지오메트리를 감지한다.

```bash
ROS_DOMAIN_ID=138 isaacpjt/repair_shop/run_isaac.sh \
  --headless --robots robot1,robot2 --physics-lidar
```

`spawn_from_config: true`인 테스트 worktree를 사용한다. robot1의 scan과
robot2의 scan이 발행된 뒤 PC A와 B의 `robots:=robot1,robot2`를 실행한다.
기본 RTX 모드는 같은 문제를 재현했으므로 이 명령에 물리 LiDAR 옵션을
포함한다.

두 로봇 통합 검증은 사용자 요청에 따라 **272.0초**에서 종료했다.
이 구간에 로봇별 scan은 각각 **2,067건** 수신했다. ROS 명령은 두 로봇의
독립 주행과 팔 pick으로 검증했고, 관제 경유 실제 리프트 승강과 정지,
복구 결과는 DB에서 SUCCESS 5건 및 STOPPED 1건을 확인했다.

robot2 Nav2 lifecycle 활성화와 동시 MoveTo는 남아 있다. Fake smoke는
운반 단계에서 실패했다. GUI/Web 직접 조작은 수행하지 않았다.

[두 로봇 Run 보고서](run_004_dual_physics_scan/report.md) · [센서 그래프](run_004_dual_physics_scan/figures/measurements.png)

## lift_2 설정 통일

사용자 요청으로 lift_2도 lift_1과 동일한 하한 -0.9438 m, 상한 0.20 m,
속도 0.12 m/s, stiffness 3,500,000, damping 160,000을 사용하도록 수정했다.
오프라인 USD 검사에서 양 리프트 값 일치, `./test.sh` 106개 통과.
동적 무부하/적재 동작은 NOT TESTED. 기록:
[USD 비교](run_20261213T070709855100Z_IsaacSim01_issue_022_lift_integration_dab72175/report.md) ·
[회귀 검사](run_20261213T070714954403Z_IsaacSim01_issue_022_lift_integration_262f8574/report.md).

## robot1·robot2 및 리프트 통합 재검증

2026-12-13 ROS_DOMAIN_ID=137에서 PhysX LiDAR 구성으로 Play 300.10초를 유지했다.
양 scan 수신을 시작 조건으로 한 시간 동안 robot1·2 각각 scan 1,696건,
odom 10,176건, drive_mode 1,369건을 받았고 각 cmd_vel subscriber에 zero 명령을
전달했다. lift_1·2 각각 상승·하강 ROS 명령이 모두 `ok`로 끝났다. 로봇 AABB와
환경/리프트/차량의 정적 겹침은 없었다. AABB는 정적 근사이며 PhysX 접촉 pair,
수동 GUI 버튼, 주행 명령 및 화면 캡처는 미검증/N/A다. Isaac 앱은 검증 종료 후
수동 종료했다.

같은 2로봇 구성의 기본 RTX LiDAR 비교는 약 23.5초에 scan 메시지 없이
`free(): corrupted unsorted chunks` 및 Carb crash reporter 경고로 실패했다.
덤프와 로그를 보존했으며 우현님 담당 LiDAR·복제·주행 코드는 수정하지 않았다.
PhysX 결과, 토픽 측정, AABB 검사 및 RTX 실패 로그:
[300초 Isaac 실행](../two_robot_lift_validation/run_20261213T072423765598Z_IsaacSim01_two_robot_lift_validation_03680ee3/report.md) ·
[ROS 모니터](../two_robot_lift_validation/run_20261213T072639708141Z_IsaacSim01_two_robot_lift_validation_58ac102f/report.md) ·
[정적 AABB](../two_robot_lift_validation/run_20261213T072912716686Z_IsaacSim01_two_robot_lift_validation_d6e55f4c/report.md) ·
[RTX 비교](../two_robot_lift_validation/run_20261213T073220497516Z_IsaacSim01_two_robot_lift_validation_fd83cfa1/report.md).

PR 전 회귀 확인으로 `./test.sh` 106개와 `ROS_DOMAIN_ID=137 ./test.sh --smoke`
한 사이클이 모두 통과했다. [단위 테스트 Run](run_20261213T075429153577Z_IsaacSim01_issue_022_lift_integration_fd7b3409/report.md) ·
[Fake smoke Run](run_20261213T075536266401Z_IsaacSim01_issue_022_lift_integration_134b6931/report.md).

## 자동차 입구 충돌 경계 분석 및 세션 수정

2026-12-14 로그에서 car_2 입고는 `(18.580, -3.000) m`에서 정지했고 접촉 경로는
`/World/Floor`, `/World/ExteriorApron`이었다. USD bounds 측정상 두 충돌체 상면은 모두
z=0 m이며 x=20 m에서 끝과 시작이 맞닿고, Sonata 길이는 약 5.024 m다. 높이 단차는
확인되지 않았고, 차량이 두 정적 충돌체 경계를 가로지르는 조건이 원인 후보로 남았다.
`lift_setup.py`에서 Floor/ExteriorApron의 별도 충돌을 하나의 비가시 mesh로 바꾸되, 실제 낮춤 상태의 리프트 캐리어 XY 범위에는 8cm 피트 개구부를 남기도록 수정했다. USD 측정상 캐리어 프레임 하단은 약 −0.183m, 패드 바닥은 +0.008m, 윗면은 +0.048m라 캐리어는 피트에서 움직이고 패드가 차량을 받는 구조다. 세션 레이어 변경이며 원본 USD/시각 형상은 유지한다. mesh collider 및 물리 입출고는 NOT TESTED:
[충돌 경계와 피트 기록](../vehicle_inout/run_20261214T021753Z_IsaacSim01_vehicle_entry_ground_seam_6d4a2b81/report.md).
