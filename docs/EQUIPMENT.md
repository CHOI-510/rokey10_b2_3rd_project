# 장비 · 리프트 1 · 2 · 차량

> 기준: main `17dd8f8` (#105 병합). [아키텍처 · 장비 시퀀스](ARCHITECTURE.md#장비) · [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

| 장비 | 구현 | 검증 |
|---|---|---|
| 리프트 1 · 2 | 관제 · GUI · 웹 · DB · fake · Isaac `LiftMotion` (#22) | Isaac 단독 · 동시 · 반복 승강 · 정지 후 복구 9건 `ok` ([기록](../experiments/issue_022_lift_integration/comparison_report.md)) |
| 차량 2대 | 관제 · GUI · 웹 · DB · fake · Isaac `VehicleMotion` (#38) | Isaac 부분: car_1 → lift_1 입고 · 차량 실은 승강 · car_1 출고 각 1회 `ok`. car_2 입고는 입구 바닥 경계에서 정지, 출고 timeout 실패 기록 있음 ([기록](../experiments/vehicle_inout/)) |
| RMF lane closure (L3-A) | `rmf.launch.py zone_lanes:=true` (#60 · #70) | Fake 2대만 ([RMF 실행](../repair_openrmf/RMF_RUNBOOK.md)) |


로봇 시나리오와 별개로 **관리자 GUI · 작업자 웹 · CLI 에서 수동 조작**하는 정비소 설비. 로봇 배정 대상이 아니다 (`robots.yaml` 과 별개).
1차 통합에서는 부분 실행 (켜고 싶은 장비만). 시나리오에 묶는 것(예: 정비 시작 시 리프트 자동 상승)은 2차 이후 결정.

## 흐름

```
GUI · 웹 · CLI ──/equipment/command (EquipmentCommand · 서비스)──▶ 관제 (검사 · 안전 규칙 · 상태 기억 · DB equipment_log)
   관제 ──/<장비>/equipment_task (EquipmentTask 액션)──▶ fake 서버  또는  equipment_bridge_server
   equipment_bridge_server ──/<장비>/equip_cmd ↔ equip_result (String)──▶ Isaac (equipment_link.py)
상태: 관제 → /control/status 의 equipment[] (EquipmentState) → GUI 「장비 상태」 표
```

팔과 같은 구조다 (Isaac 은 `repair_interfaces` 를 못 쓰므로 bridge 가 문자열로 번역).

예) GUI 「리프트 1 올리기」 한 번에 오가는 것

| 순서 | 무엇 | 이름 · 내용 |
|---|---|---|
| 1 | 서비스 요청 · 즉시 응답 | `/equipment/command` {lift_1, raise} → `accepted: true` (거절이면 이유) |
| 2 | 액션 goal | `/lift_1/equipment_task` {operation: raise} |
| 3 | 토픽 → Isaac | `/lift_1/equip_cmd` `"3f2a-1 raise"` |
| 4 | 진행 (선택) | `/lift_1/equip_result` `"3f2a-1 phase raise"` → 액션 feedback `phase` → 상태판 |
| 5 | 완료 | `/lift_1/equip_result` `"3f2a-1 ok"` (캐리지가 설정된 `raised` 위치에 도달한 뒤) → 액션 result `success: true` |
| 6 | 상태 | `/control/status` 의 `equipment[lift_1]` = 대기 · `raised` · DB `equipment_log` 한 줄 |

정지는 1 에 `stop` → 관제가 액션 cancel → bridge 가 `"<id> stop"` → Isaac 이 그 높이에서 멈추고 `fail stopped`.

## 장비 · 명령 (`repair_common/config/equipment.yaml`)

| 장비 (namespace) | 명령 | target | GUI 버튼 |
|---|---|---|---|
| `lift_1` · `lift_2` (Isaac Station1 · Station2) | `raise` · `lower` | 없음 | 올리기 · 내리기 |
| `car_1` · `car_2` (차량마다 1개) | `enter` (입고) · `exit` (출고) | 입고 = `lift_1` · `lift_2` / 출고 = `parking_1` · `parking_2` (건물 밖 대기 자리) | 입고 · 출고 (대상 선택이 버튼마다 따로) |
| 공통 | `stop` | 없음 | 정지 (진행 중 명령 취소) |

장비 · 명령 · 장소를 늘릴 땐 `equipment.yaml` 만 고친다 → 관제 검사 · GUI 버튼 · fake 서버가 같이 바뀐다. `./test.sh` 로 확인.

## 관제 규칙 (`operations/repair_control/equipment.py`)

- 장비마다 명령 1개씩. 실행 중이면 거절, `stop` 은 취소.
- 비상정지 → 진행 중 장비 명령 모두 취소 · 새 명령 거절.
- 차량 입출고는 그 리프트가 **내려가 있고 멈춰 있을 때만**. 입고는 차가 주차 자리에 있을 때, 출고는 리프트에 있을 때.
- 정비구역(리프트) 하나에 차 1대, 주차 자리 하나에 차 1대.
- **그 구역 정비 작업이 끝나기 전엔 출고 불가** (진행 중 작업 = 끝나지 않은 같은 작업장 작업).
- 차량이 드나드는 중인 리프트는 못 움직인다 (들어오는 중 · 나가는 중 모두).
- 위치는 **성공한 명령**으로 관제가 기억한다 (리프트 `lowered`/`raised`, 차량 `parking_N`/`lift_N`).
  중간에 멈춘 리프트는 `unknown` → 작업자가 올리기/내리기로 다시 확정해야 차량이 드나든다.
- 관제를 재시작하면 리프트는 `lowered`, 차량은 `equipment.yaml` 의 `start` 로 가정한다 → 재시작 전에 장비를 그 상태로 둔다.

### 동선 잠금 (차량)

차량은 Nav2 없이 정해진 길로 달리고 **로봇을 피하지 않는다.** 그래서 겹치지 않게 하는 건 관제 책임이다.

- 구역 정의: `locations.yaml` 의 `zones` (`rect` = 로봇 현재 위치 검사 · `places` = 그 구역에 있거나 가는 길이 지나는 장소).
  명령 → 구역: `equipment.yaml` 의 `routes` (차량은 리프트별 · 입고는 target, 출고는 지금 리프트 기준).
- 명령을 누르면 관제가 구역을 **잠그려고** 한다.
  - 구역 안에 로봇이 있거나(위치) · 구역 장소에 서 있거나 · 그리로 가는 중(예약)이면 **거절** → GUI · 웹에 팝업
    `로봇이 동선에 있어 입고할 수 없습니다 [robot2(B) - 정비구역 1 진입로, lift_1_tray 에 있음] · 해당 로봇을 옮긴 뒤 다시 눌러 주세요`
    → 로봇 호출(summon) 로 옮기고 다시 누른다.
  - 다른 장비가 쓰는 구역이면 거절 (예: 차량 출입구는 차 1대씩).
- 잠긴 동안 로봇은 그 구역 장소를 예약 못 해서 **wait 지점에서 기다린다** (작업 중이면 그 단계만 멈췄다가 이어서). 화면 장소표에는 장비 id 로 표시.
- 성공하면 푼다. 차가 출발한 뒤 실패 · 정지하면 **잠금을 유지**하고 "차 위치 확인 필요" 를 띄운다.
  - 차가 실제로 있는 자리를 눈으로 확인하고 GUI · 웹 「위치 확인」 또는 `cli equip car_1 confirm parking_1` → 구역이 풀리고 대피한 로봇이 돌아온다.
  - 아직 길 위에 있으면 먼저 치운다. Isaac 은 멈춘 차에 `enter` 를 다시 보내면 `vehicle_already_active` 로 거절하므로 장면에서 차를 제거하거나 Isaac 을 다시 시작한다.
  - 확인 전에는 정비구역이 「입출고 중」으로 보이고 입고된 차로 치지 않는다. 그 차에는 같은 명령 재시도와 위치 확인만 보낼 수 있다.
  - 유지되는 동안 그 길로 가는 로봇은 기다린다. RMF 에서 `zone_lanes` 가 꺼져 있으면 모든 새 RMF 이동이 보류된다.
  - 잠금은 메모리에만 있다. 멈춘 차가 있을 때 관제를 다시 켜면 잠금이 사라진다.
- 리프트 올리기/내리기는 동선 잠금 없음 (제자리 동작).
- 차량이 움직이는 동안 GUI · 웹 상단에 노란 경고 띠: `🚗 차량 2 리프트 2 입고 중 — 차량 출입구 · 정비구역 2 진입로 접근 금지`
  (관제 status 의 장비 BUSY 로 화면이 계산 · 인터페이스 변경 없음 · 웹 `?demo=1` 로 확인).
- `rect` 는 지금 임시. 장면 확정 후 차량 동선 실제 좌표로 (상엽 · 우현). 충전소 · wait 지점은 구역 밖에 둘 것 (`test_config` 가 검사).

## 정비구역 · 정비 작업 연동 (2차 준비 · 관제 · 화면까지 완료)

- 작업장(`locations.yaml` 의 `workplaces`) = 정비구역. `workplaces.lift_1.lift: lift_1` 으로 리프트와 묶는다.
- 관제가 구역마다 `BayState` 를 발행: 공실 · 만실(대기) · 만실(정비 중) · 입출고 중 + 차량 · 리프트 높이 · 진행 중 작업.
  관리자 GUI 「정비구역」 표 · 작업자 웹 「작업 지시」의 정비구역 버튼 아래에 표시.
- `locations.yaml` 의 `scenario.require_vehicle: true` 면 **차가 들어와 있는 구역에만 작업 요청**이 된다 (웹 버튼도 꺼짐). 1차는 `false`.
- 흐름 (2차 목표): 차량 입고 → (리프트 올리기) → 작업 요청 · 로봇 운반 → 정비 완료 · 회수 → (리프트 내리기) → 출고.
  지금은 각 단계를 버튼으로 누른다. 자동으로 이어 붙일지는 2차에서 결정.
- Isaac 쪽 차량(`VehicleMotion`)은 #38 로 들어왔다(아래 「Isaac 약속」). 차량 동작이 불안할 때는 fake 로 돌린다 (`real:=lift_1,lift_2` 처럼 차량만 빼고).
- `move_backend:=rmf` 에서 `zone_lanes:=true` 면 구역 잠금이 RMF lane closure 로도 나가고, `lane_ack` 를 받은 뒤에만 장비 명령을 보낸다. 차량 경로는 리프트별(`vehicle_route_lift1` · `vehicle_route_lift2`)로 닫는다 ([RMF 실행](../repair_openrmf/RMF_RUNBOOK.md)).

차량 입출고 실행 절차와 정지 증상별 로그 판독은 [자동차 입출고 트러블슈팅](VEHICLE_INOUT_TROUBLESHOOTING.md)을 참고한다.

## 실행

```bash
# fake 로 전체 (GUI 의 장비 조작 버튼까지)
ros2 launch repair_bringup fake_all.launch.py equipment:=true
# 통합: 리프트만 Isaac · 나머지는 fake
ros2 launch repair_equipment fake_equipment.launch.py real:=lift_1,lift_2
ros2 launch repair_equipment fake_equipment.launch.py real:=all
# CLI
ros2 run repair_control cli equip lift_1 raise
ros2 run repair_control cli equip vehicle enter lift_2
ros2 run repair_control cli equip lift_1 stop
ros2 run repair_control cli status          # [장비] 상태
# fake 실패 테스트
ros2 param set /lift_1/fake_equipment_server fail true
```

## Isaac 약속 (상엽)

`isaacpjt/repair_shop/equipment_link.py` 가 `/<장비>/equip_cmd` 를 받아 실행한다. `sim_config.yaml` 의 `equipment:` 를 채우면 `run_sim.py` 가 켠다.

| 방향 | 토픽 | 내용 |
|---|---|---|
| bridge → Isaac | `/<장비>/equip_cmd` | `"<id> <operation> [target]"` · `"<id> stop"` |
| Isaac → bridge | `/<장비>/equip_result` | `"<id> ok"` · `"<id> fail <이유>"` · `"<id> phase <진행>"` (선택 · 여러 번) |

- `id` 는 `<세션>-<번호>` (bridge 를 재시작하면 세션이 바뀜). 같은 id 는 한 번만 실행.
- **실제 상태를 확인한 뒤에만 ok** (리프트 캐리지 높이 · 차량 위치). teleport 로 성공 흉내 금지.
- `stop` 을 받으면 그 자리에서 멈추고 `fail stopped`.
- **리프트와 차량은 Isaac 에서 동작한다.** `run_sim.py` 가 Play 전에 데모 장면
  (`repair_world_12.11.usd`)의 리프트를 Station1 · Station2 에 참조로 배치하고,
  임시 상자(LiftBase · LiftPost · Car1 · Car2)는 끈다. Sonata 는 미리 리프트에 올려두지 않는다.
  `VehicleMotion` 의 `enter lift_N` 이 출입구 waypoint 에서 Sonata 를 한 대 생성해
  동적 강체로 곡선 경로를 따라 이동시키고, 리프트 패드 중앙에서 정지한다. `exit parking_N` 은
  하강한 리프트에서 입고 경로 waypoint를 역순으로 따라 전 구간 후진하고, 입고 시작 위치를
  통과하면 차량을 제거한다. raised target은 `lift_setup.py`, 입고 경로와 가감속 값은
  `sim_config.yaml` 의 `vehicle_defaults` 에서 관리한다. 변경 설정은 GUI/PhysX 재검증 전이다.
  리프트는 기존 `LiftMotion` 이 PhysX 캐리지 위치로 완료를 판정한다. 끄려면
  `sim_config.yaml` 의 `equipment.lift_N.enabled: false`.
- 관제는 시작할 때 차량 위치를 논리적으로 `parking_N` 에 둔다. 외부 주차장 에셋이나
  차량은 미리 만들지 않으며, `enter` 요청을 받으면 출입구 waypoint 에서 생성한다.
  출고가 끝나면 차량 Prim 을 제거하고 요청한 `parking_N` 상태만 기록한다.
- Isaac 쪽 혼자 확인 (bridge 없이):

```bash
ros2 topic echo /lift_1/equip_result
ros2 topic pub --once /lift_1/equip_cmd std_msgs/String '{data: "t-1 raise"}'
ros2 topic pub --once /lift_1/equip_cmd std_msgs/String '{data: "t-2 lower"}'
```

## 아직 안 하는 것 (2차 이후)

- 동선 **자동 대피**: 지금은 로봇이 있으면 거절(사람이 옮김). 2차: 관제가 걸린 로봇을 구역별 대피 자리(`refuge`)로 보내고(로봇 상태 `YIELDING` · 작업 일시정지) 다 빠지면 이동 → 끝나면 원래 일로 복귀 · 못 비키면 그때 팝업.
- 경로가 동선을 **가로지르는** 로봇: 관제는 목적지만 안다 → 2차 Nav2 Keepout Filter (잠긴 구역을 costmap 마스크로 · 우현).
- 차량 Isaac 쪽 안전 백업: 경로 주행 중 앞 1 m 안에 로봇 prim 이 있으면 정지 (`VehicleMotion`).
- 정비 시나리오와 자동 연동 (작업 요청 → 차량 입고 → 리프트 상승 …).
- Open-RMF 에 장비 자체를 등록 (RMF lift/door 개념으로 붙일 수 있음). 지금은 구역 → lane closure(L3-A)까지만 있다.
