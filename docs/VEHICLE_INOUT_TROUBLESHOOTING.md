# Sonata 자동차 입출고 트러블슈팅

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

차량 입출고는 `VehicleMotion`이 Sonata를 동적 강체로 생성해 USD waypoint를 따라 움직이고, 출고 때 입고 경로를 역순으로 후진한다. 관련 설정은 `isaacpjt/repair_shop/sim_config.yaml`의 `vehicle_defaults`, 장비 ROS 명령은 `car_1`·`car_2` namespace를 사용한다.

## 실행 전 확인

터미널별로 ROS domain과 workspace overlay를 맞춘다. Isaac Sim은 한 번만 실행한다.

**터미널 1 — Isaac Sim**

```bash
cd ~/3rd_project_ws/src/repair_project
ROS_DOMAIN_ID=137 isaacpjt/repair_shop/run_isaac.sh --robots robot1 --physics-lidar
```

**터미널 2 — Isaac 장비 bridge와 fake 장비**

```bash
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=137
ros2 launch repair_equipment fake_equipment.launch.py real:=lift_1,lift_2,car_1,car_2
```

**터미널 3 — 관제 GUI**

```bash
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=137
ros2 launch repair_bringup pc_b.launch.py robots:=robot1
```

`install/setup.bash`는 저장소 폴더 안이 아니라 workspace 루트(`~/3rd_project_ws`)에서 source 한다. `Package not found`가 나오면 경로와 overlay부터 확인한다. Isaac Python 터미널에는 `setup_env.sh`를 source하지 않는다.

## 정상 입출고 순서

1. 관제 상태에서 선택한 리프트가 `lowered`이고 정지 상태인지 확인한다.
2. 관제의 자동차 입고 버튼에서 대상 리프트를 고르고 실행한다. CLI를 쓸 때는 다음과 같다.

   ```bash
   ros2 run repair_control cli equip car_1 enter lift_1
   ```

3. `/car_1/equip_result`의 `ok` 응답과 차량 정차를 확인한다. `accepted`는 접수 응답이고 완료 응답은 별도다.
4. 관제에서 해당 리프트를 올린다. 작업 중 차량은 이동하지 않는다.
5. 리프트를 내린 뒤, 정비 작업이 끝나 출고가 허용된 상태에서 출고 버튼을 누른다.

   ```bash
   ros2 run repair_control cli equip car_1 exit parking_1
   ```

출고는 입고 경로를 역순으로 후진한다. 출입구를 충분히 통과해 정상 완료되면 차량 Prim이 제거된다. 중간 정지 시 `stop`을 사용할 수 있다.

## 증상별 점검

| 증상 | 확인할 내용 | 조치 |
|---|---|---|
| 입고/출고 버튼이 거절됨 | `/control/status`에서 리프트 위치, BUSY/unknown 상태, 정비 작업 완료, 동선 잠금 및 차량 위치를 확인 | 리프트를 내려 완전히 정지시킨다. 동선 점유 로봇은 먼저 이동시킨다. 차량이 이미 생성되어 있거나 위치가 불명확하면 반복 명령 전에 로그와 관제 상태를 확인한다. |
| ROS 장비 명령에 응답이 없음 | 아래 `equip_result` topic에 publisher/subscriber가 있는지, 세 터미널의 `ROS_DOMAIN_ID`가 모두 137인지 확인 | Isaac과 bridge 실행 인자를 맞추고 토픽명을 확인한다. `real:=...` 목록에 실제 Isaac 장비를 포함한다. |
| `Package not found` 또는 `ros2` 없음 | 현재 디렉터리와 workspace overlay 확인 | workspace 루트에서 `/opt/ros/jazzy/setup.bash`와 `install/setup.bash`를 source한다. |
| 차량이 바닥 경계에서 멈춤 | `/tmp/run_sim.log`에서 `[vehicle] stall`의 위치, `contacts`, 명령 속도와 실제 속도를 확인 | 최신 코드로 Isaac을 재시작했는지 확인한다. 아래에 기록된 자동차 2 경계 정지 건은 새 ground mesh 적용 후 PhysX 재검증이 필요하다. |
| 출구 가까이에서 잠깐 멈추거나 완료되지 않음 | `diag op=exit`의 거리, `speed_cmd`, `vel`, 이후 `exit complete` 및 `/car_N/equip_result` 확인 | 정차 감속 구간인지 실제 접촉 정지인지 구분한다. `stall ... contacts=[...]`가 있으면 접촉체 Prim을 보존한다. timeout만 늘리지 않는다. |
| 출고가 전진하거나 이상한 방향으로 감 | 로그의 `gear`가 `-1`인지, 각 phase가 입고 경로 역순인지 확인 | 현재 설계는 입고 경로 waypoint를 역순으로 사용한다. 기존 프로세스에 예전 Python 코드가 남아 있지 않도록 Isaac을 한 번 재시작한다. |
| Isaac에 코드 수정이 반영되지 않음 | 실행 시작 시각과 로그의 장면 로딩 메시지 확인 | 실행 중인 Isaac 하나를 정상 종료한 다음 수정된 버전으로 재시작한다. 두 번째 Isaac을 병렬 실행하지 않는다. |
| 자동차가 리프트에 올라가지 않거나 캐리어가 바닥과 충돌함 | 리프트 lowered 상태, `LiftPad` 접촉, 캐리어 피트 개구부 생성 로그를 확인 | 캐리어 프레임은 계산상 지면 아래 약 0.183m, 패드 바닥은 +0.008m, 패드 윗면은 +0.048m다. 세션 물리는 캐리어 XY 주위 8cm를 바닥 충돌에서 비우도록 구성했다. 최신 변경은 PhysX에서 아직 확인되지 않았다. |
| Fake smoke가 `배정 가능한 로봇 없음`으로 실패함 | 같은 ROS domain에 기존 `/control_node`, GUI 또는 로봇 action server가 실행 중인지 확인 | 기존 실행을 정리하거나 별도 ROS domain에서 단독 실행한다. 사용자 Isaac/관제 프로세스를 확인 없이 종료하지 않는다. |

## 현재까지 확인된 사례와 한계

- 저장된 로그에서 자동차 1은 lift_1 입고와 출고를 완료했다. 다른 실행에서 자동차 2는 입고 중 `(18.580, -3.000)m`에서 `/World/Floor`와 `/World/ExteriorApron`에 접촉한 채 정지했다. 두 원래 충돌체 상면은 z=0이고 x=20m에서 맞닿는다.
- 자동차 2 출고는 과거 실행에서 `(21.420, 약 -3.000)m`에 멈췄다. 당시 실행 코드의 contact logger가 NumPy 배열 판정 오류를 내 접촉체를 읽지 못했다. logger는 수정했지만 이 출구 증상은 최신 코드로 재현 검증되지 않았다.
- 지면 충돌 seam을 연속 mesh로 대체하고 리프트 캐리어 밑에는 개구부를 남기는 코드를 추가했다. 이는 원본 USD를 수정하지 않는 session-layer 구성이다. **실제 Isaac PhysX의 자동차 2 입고, 두 차량 입출고, 승강 및 캐리어 간섭은 아직 미검증**이다.
- `tools/experiment/check_vehicle_routes.py`는 lift_1/lift_2 입고와 역순 출고 모두 운동학 모델에서 정착한다고 확인했지만, 물리 충돌 검증은 아니다.
- `./test.sh`는 106개 통과했다. Fake smoke는 실행 중인 관제와 같은 ROS domain의 중복 `/control_node`가 있어 환경 충돌로 판정 불가였다.

## 로그 및 실험 기록

```bash
tail -f /tmp/run_sim.log
rg -n '\[vehicle\]|equip_result|stall|exit complete|enter complete' /tmp/run_sim.log
ros2 topic echo /car_1/equip_result
ros2 topic echo /car_2/equip_result
```

기록과 좌표 측정은 [실험 색인](../experiments/experiment_index.csv)의 `vehicle_inout` 항목에 있다. 원본 로그는 `/tmp`의 로컬 파일이므로 다른 PC에서는 접근할 수 없다. 주요 보고서:

- [입구 바닥 경계 및 리프트 피트 측정](../experiments/vehicle_inout/run_20261214T021753Z_IsaacSim01_vehicle_entry_ground_seam_6d4a2b81/report.md)
- [자동차 2 출고 정지 진단](../experiments/vehicle_inout/run_20261214T020802Z_IsaacSim01_vehicle2_exit_contact_diagnosis_8c1a4f2d/report.md)
- [오프라인 경로 검사](../experiments/vehicle_inout/run_20261214T024028Z_IsaacSim01_vehicle_route_geometry_check_3e9ab614/report.md)
- [Fake smoke 환경 충돌](../experiments/vehicle_inout/run_20261214T024348Z_IsaacSim01_fake_smoke_domain_conflict_4b915e02/report.md)
