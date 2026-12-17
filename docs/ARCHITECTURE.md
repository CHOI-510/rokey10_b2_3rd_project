# 정비소 시스템 아키텍처

최종 시연의 동작 범위와 실행 인수는 [최종 시연 실행 가이드](handoff/FINAL_DEMO_RUNBOOK.md)를 참고합니다.

> 기준: main `17dd8f8` (#105 병합). 기능별 구현 · 검증 수준은 [로드맵 「지금까지」](ROADMAP.md#지금까지). [인터페이스](INTERFACES.md) · [RMF 실행](../repair_openrmf/RMF_RUNBOOK.md) · [PR #51 통합 상태](PR51_BASELINE.md)

`repair_bringup`이 PC별 ROS 프로세스를 실행한다. 기본은 PC 마다 `up.launch.py` 한 줄이며, 역할(`sim` · `nav` · `arm` · `vision` · `control`)을 어느 PC 가 맡을지는 [`deploy.yaml`](../repair_common/config/deploy.yaml) 배치(`solo` · `two` · `three` · `three_nav` · `three_split`)로 정한다. 아래 PC A/B/C 는 역할 이름으로 읽으면 된다 (예: `two` 배치는 A 가 비전까지, `three` 는 C 역할을 GPU B 가 맡음). 소스 경로는 `~/3rd_project_ws/src/repair_project`이며 빌드 결과는 `~/3rd_project_ws/{build,install,log}`에 생긴다.

| 실행 위치 | 담당 | 구성 |
|---|---|---|
| PC A · Isaac GPU | 상엽(환경·장비), 우현(주행), 지환(팔) | 별도 Isaac 런타임, 로봇별 MoveTo 및 PickPlace 서버, Nav2, 장비 bridge(기본 포함), 선택 협동 운반 브리지 |
| PC B · 관제 | 은정 | 관제, 프로세스 내부 SQLite, PyQt GUI, 선택 rosbridge · 정적 웹, 선택 Open-RMF(`rmf.launch.py`) |
| PC C · 비전 | 지환 | 로봇 공용 Detect 서버 하나 (GPU) |
| PC A/B/C 공통 | 은정 | generated interfaces, 공통 이름·설정, bringup launch |

## 로봇과 품목

기본 가동 목록은 robot1·2·3이며 robot4까지 설정되어 있다. `robots:=`를 지정할 때는 PC 간 동일한 목록을 사용한다.

| 로봇 | 장착 (`robots.yaml` `hardware`) | 맡는 품목 (`locations.yaml` `items.*.requires`) |
|---|---|---|
| robot1 · robot2 | `gripper` (투핑거) | 공구 3종(드릴 `driver` · 스패너 `wrench` · 소켓렌치 `socket_wrench`), `part_A` · `waste`, 앞 범퍼(2대 협동), 신규 공구상자 A · B · 전구박스 · 엔진오일통 · 워셔액통 |
| robot3 · robot4 | `suction` (4컵 흡착) | 신규 재고박스 소 · 대 (`stock_box_s` · `stock_box_l`) |

관제 `Allocator`는 품목의 `requires`와 로봇의 `hardware`가 같은 로봇만 고른다. 지정 로봇이 맞지 않으면 `<로봇> 배정 불가: <품목>에 <장착> 필요`, 맞는 장착의 로봇이 설정에 없으면 `<장착> 로봇 없음: <품목>`으로 거절한다. GUI와 웹의 지정 로봇 목록도 같은 규칙으로 거른다.
신규 7종은 설정 · 관제 · 화면 · DB 에 연결돼 있고 초기 재고는 0 이다. 공구상자 2종과 소매 품목 3종은 #101의 품목별 비전 모델 경로가 있다. 재고박스 소·대는 해당 모델에 포함되지 않는다. Isaac 품목 설정 및 실물리 파지 연동 범위는 [팔](../repair_manipulator/README.md)과 [비전](../repair_vision/README.md)을 참조한다.

## 구성도

```mermaid
flowchart LR
    subgraph B["PC B"]
        UI["관리자 GUI · CLI · 작업자 웹(rosbridge)"] --> C["repair_control · control_node<br/>Allocator · FSM · reservations · EquipmentManager"]
        C --> DB[("repair_database · SQLite")]
        C -. "선택 백엔드 주입" .-> R["repair_openrmf<br/>Open-RMF<br/>schedule · repair_rmf adapter · task_state_relay · (dispatcher)"]
    end
    subgraph A["PC A"]
        N["repair_navigation · move_to_server + Nav2 (+EKF · AMCL)"]
        P["repair_manipulator · pick_place_server"]
        K["cooperative_bridge_server (선택)"]
        E["repair_equipment · bridge / fake"]
        I["Isaac Sim · ROS 2 Bridge"]
    end
    subgraph Cc["PC C"]
        V["repair_vision · detect_server"]
    end
    C -->|"/robotN/move_to (reservations)"| N
    R -->|"/robotN/move_to"| N
    C -->|"/robotN/pick_place"| P
    C -->|"/vision/detect"| V
    C -->|"/cooperative_transport"| K
    C -->|"/<장비>/equipment_task"| E
    N <-->|"scan · odom · cmd_vel (· imu · wheel_states)"| I
    P <-->|"arm_cmd / arm_result"| I
    K <-->|"/coop_cmd / /coop_result"| I
    E <-->|"equip_cmd / equip_result"| I
    I -->|"wrist_cam RGB-D"| V
```

## 노드

| 패키지 · 실행 파일 | 실행 위치 · launch | 역할 |
|---|---|---|
| `repair_control` `control_node` | PC B `pc_b` · `fake_all` | 관제 서비스, 배정, 작업 FSM, 장소 예약 · 구역 잠금, 장비 명령 검사, `/control/status` 발행 |
| `repair_openrmf` `control_node` | PC B `extensions/repair_openrmf/rmf.launch.py` | 동일 관제에 RMF 백엔드 주입, RMF 요청 원장 및 위치·정지 진단 |
| `repair_control` `cli` | 아무 PC | 관제 서비스 호출 · 상태 보기 · smoke |
| `repair_gui` `worker_gui` | PC B `pc_b` | PyQt 관리자 화면 |
| `rosbridge_websocket` + 정적 웹 | PC B `web.launch.py` (`web:=true`) | 작업자 태블릿 웹 |
| `rmf_traffic_schedule` · `repair_rmf` `adapter` · `task_state_relay` · `rmf_task_dispatcher`(`allocator:=rmf_bid`) | PC B `rmf.launch.py` | RMF 교통 조율 · fleet adapter · 작업 상태 중계 · 입찰. `repair_rmf`는 별도 저장소(pin `rmf_policy.yaml`) |
| `repair_navigation` `move_to_server` (fake: `fake_move_to_server`) | PC A `robot.launch.py` (로봇별) | MoveTo → Nav2, 정차 확인 · 보정 |
| Nav2 · `ekf_node` · AMCL | PC A `robot.launch.py` | 경로 · 측위. `sensor_odom:=true`면 `wheel_odometry` + IMU 를 EKF 입력으로 사용 |
| `repair_navigation` `encounter_coordinator` | PC A `pc_a` (`encounter_yield:=true`) | 로봇끼리 마주칠 때 양보 조정(선택) |
| `repair_manipulator` `pick_place_server` (fake: `fake_pick_place_server`) | PC A `robot.launch.py` (로봇별) | PickPlace 액션 ↔ Isaac 문자열 팔 명령 |
| `repair_manipulator` `cooperative_bridge_server` (fake: `repair_control` `fake_cooperative_executor`) | PC A `pc_a` (`cooperative_transport:=true`) | 협동 운반 액션 ↔ Isaac 협동 실행기 |
| `repair_equipment` `equipment_bridge_server` (fake: `fake_equipment_server`) | PC A `fake_equipment.launch.py` (`pc_a` 기본 포함) | 리프트 · 차량 EquipmentTask ↔ Isaac 문자열 |
| `repair_vision` `detect_server` (fake: `fake_detect_server`) | PC C `pc_c` | 손목 RGB-D + YOLO 세그멘테이션 → base 좌표 |

## 작업 흐름

1. GUI·웹·CLI가 품목과 작업장을 관제에 요청한다. 관제는 재고, 품목의 장착 조건, 가용 로봇과 배터리를 확인하고 품목당 로봇 한 대를 배정한다(앞 범퍼는 두 대).
2. 관제는 장소를 예약하고 이동 → 감지 → 집기 → 트레이 배치를 수행한다. 운반 로봇은 작업장 옆 대기 칸에서 기다리고 작업은 `ASSISTING`에 들어간다 (`after_deliver: stay` · 축소판 `return` 은 복귀).
3. 작업자가 정비 완료 신호를 보내면 대기하던 같은 로봇이 폐부품 회수, 공구 반납 및 복귀를 진행한다 (`return` 모드는 가용 로봇을 다시 배정). 관제는 처리 결과를 상태 토픽에 내보내고 DB에 기록한다.
4. Isaac은 센서와 구동에 표준 ROS 메시지를 사용한다. Nav2와 팔·비전 서버가 시뮬레이터와 관제 사이를 연결한다. PR #51 실행부(unified 장면, 손목 RGB-D, YOLO Detect, 실제 물리 파지와 트레이 전송, 협동 운반 실행기)가 이 구조에 붙어 있다.

```mermaid
sequenceDiagram
    participant U as GUI·웹·CLI
    participant C as 관제 FSM
    participant N as MoveTo / Nav2
    participant V as Detect
    participant P as PickPlace / Isaac
    U->>C: WorkRequest(품목, 작업장, 지정 로봇)
    C->>C: 재고 · requires=hardware · 배터리 확인, 배정, DB 접수(재고 차감)
    C->>N: 보관 장소 (예약 · 차 있으면 wait 지점 대기)
    C->>V: Detect(로봇, 품목)
    C->>P: PICK → 베이스 트레이
    C->>N: 작업장 트레이
    C->>P: PLACE tray
    C->>N: 작업장 대기 칸
    C-->>U: ASSISTING
    U->>C: WorkDone
    C->>N: 작업장 트레이
    C->>V: 재인식
    C->>P: PICK (폐부품 · 공구)
    C->>N: 반납 장소 (rack · bin)
    C->>P: PLACE rack / bin
    C->>N: 충전소 복귀
    C-->>U: SUCCESS · 실패나 취소 시 관제는 정지 확인 및 안전 복구 경로 적용
```

## 저장소 경계

관제의 `Inventory`, `TaskManager`, `EventLog`와 FSM이 작업과 운영 정책을 결정한다. `repair_database`는 같은 프로세스의 Python API로 저장·복원·집계를 담당한다(공통 스키마 v10). RMF 요청 원장과 실행 허가는 선택 확장이 같은 DB에서 초기화한다. GUI와 웹은 ROS 상태·서비스를 이용하고, 브라우저는 rosbridge를 경유한다. 웹은 `web.launch.py`가 공통 YAML로 만든 `config.json`이 없으면 요청을 받지 않는다(`?demo=1` 미리보기만 예외). [저장 구조](DATABASE.md) · [ROS 계약](INTERFACES.md)

## 이동

장소 · 도로망은 #85 새 지도 기준이다: 로봇 정차 지점만 `locations.yaml` 에 두고(27곳), RMF 도로망(`rmf_topology.yaml`)은 가운데 큰 길(차량 길 위)에 우측통행 일방 2차선 + 차선 변경 사다리 + 목적지 양방향 진입로 + 충전소 빗 구조다. `rmf_graph` 가 `shop_collision` 지도에서 외접원 0.688 m 여유와 충전소 왕복 도달을 검사한다. 그림: [README 지도](../README.md#map) · 다시 그리기 `extensions/repair_openrmf/tools/render_shop_map.py`.

기본 경로는 `reservations` 백엔드와 로봇별 `MoveTo`다. 관제가 목적지를 예약하고 차 있으면 그 장소의 `wait` 지점에서 기다리게 한다.

`MoveTo`에는 `mode`(`TRANSIT` · `WAIT` · `FINAL`, 빈 값 = `FINAL`)가 있다. 관제는 지금 mode 를 비워 보내므로 모든 이동이 기존 정밀 정차(`FINAL`)로 끝난다. 다른 모드는 직접 호출 · 시험용이다.
`sensor_odom:=true`면 Isaac 의 `imu` · `wheel_states`로 바퀴 오도메트리를 만들어 EKF 에 넣는다(기본은 꺼짐 · Ground Truth odom). 보정된 바퀴 기구학 파일을 따로 줘야 한다. [센서 입력 계약](SENSOR_INPUT_CONTRACT.md)

기본은 `reservations` + Nav2다. `move_backend:=rmf`로 `repair_openrmf`를 선택하면 관제 예약은 그대로이고 주행 요청만 Open-RMF 를 거친다. 단계별 기능은 아래와 같다([RMF 실행](../repair_openrmf/RMF_RUNBOOK.md)).

| 단계 | 켜는 법 | 하는 일 |
|---|---|---|
| L1 · L2 | `rmf.launch.py` | 관제가 `/task_api_requests` 로 이동을 요청 → RMF Schedule 교통 조율 → adapter 가 기존 `/robotN/move_to` 호출. 요청 원장(`rmf_requests`)으로 중복 · 유실 관리 |
| L3-A | `zone_lanes:=true` | 장비 구역 잠금을 `/repair_rmf/zone_locks` 로 보내 해당 lane 을 닫고, `/repair_rmf/lane_ack` 를 받은 뒤 장비 명령 실행 |
| L3-B | `allocator:=rmf_bid` | 로봇 미지정 · 품목 1개 · 협동 아닌 요청을 RMF Dispatcher 입찰로 배정. 입찰 참가 로봇은 `/repair_rmf/dispatch_eligible` 로 제한(대기 · 배터리 · `requires`) |
| L3-C | `cooperative:=true` | 협동 운반 때 RMF 가 두 대를 집결 지점까지 보내고, 정지 · lane 닫힘 확인 후 협동 실행기 액션 호출, 끝나면 위치 재동기화 |

```mermaid
sequenceDiagram
    participant C as 관제 (rmf_backend)
    participant D as RMF Dispatcher
    participant R as RMF adapter
    participant N as /robotN/move_to
    Note over C,D: L3-B (allocator:=rmf_bid)
    C->>R: dispatch_eligible {seq, 조건 맞는 대기 로봇}
    C->>D: dispatch_task_request (go_to_place)
    D->>R: 입찰 → assigned_to
    R-->>C: task_states (assigned_to · underway)
    C->>C: 관제 기준 대기 로봇이면 원장 배정 · 이동 넘겨받음 (아니면 취소 → own 배정)
    Note over C,N: L1 · L2 (모든 rmf 이동)
    R->>N: MoveTo(x, y, yaw)
    N-->>R: success
    R-->>C: task_states (completed)
    C->>C: 도착 · 정지 확인 → 기존 FSM 계속
```

## 장비

리프트 1 · 2 · 차량 2대는 관제의 `EquipmentManager`가 GUI · 웹 · CLI 수동 명령을 검사(동시 1건 · 비상정지 · 리프트-차량 안전 규칙)한 뒤 장비별 `EquipmentTask` 서버(fake 또는 Isaac bridge)를 부른다. 로봇 배정 대상이 아니며 작업 시나리오와의 자동 연동은 아직 없다. [장비](EQUIPMENT.md)

차량은 Nav2 없이 정해진 경로로 움직이고 로봇을 피하지 않으므로, 관제가 동선 구역(`locations.yaml` `zones` · `equipment.yaml` `routes`, 차량 경로는 리프트별)을 잠근다. 잠금은 장소 예약(`reservations.py`)과 같은 락에서 처리해 로봇 예약과 겹치지 않는다. 구역에 로봇이 있으면 명령을 거절하고(GUI · 웹 팝업), 잠긴 동안 로봇은 wait 지점에서 기다린다. `capabilities.yaml` `features.evacuation` 을 켜면 거절 대신 구역 안 로봇을 `refuge_*` 로 옮기고(작업은 단계 경계에서 일시정지 · YIELDING) 잠금 해제 뒤 원위치로 되돌린다 (`evacuation.py` · fake 프로필은 켜짐). 차량 구역은 큰 길(`vehicle_route_liftN`)과 회전(`vehicle_arc_liftN`)으로 나눠 정비구역 대기 자리는 잠기지 않는다. RMF 모드에서 `zone_lanes:=true`면 구역 = RMF lane closure 로 옮긴다.

```mermaid
sequenceDiagram
    participant U as GUI·웹·CLI
    participant C as 관제 (EquipmentManager · reservations)
    participant R as RMF adapter
    participant E as 장비 서버 / Isaac
    U->>C: EquipmentCommand(car_1, enter, lift_1)
    C->>C: 안전 규칙 · 구역 안 로봇 · (rmf) 구역 근처 RMF 이동 확인
    alt 거절
        C-->>U: accepted=false (이유 팝업)
    else 수락
        C->>C: 구역 잠금 (waits 에 대기 기록)
        opt rmf · zone_lanes:=true
            C->>R: zone_locks 스냅샷
            R-->>C: lane_ack (5 s 안에 없으면 잠금 해제 · 거절)
        end
        C->>E: /car_1/equipment_task (enter, lift_1)
        E-->>C: phase 피드백 · 결과
        C->>C: 구역 해제 · equipment_log 기록
        C-->>U: /control/status equipment[] · bays[]
    end
```

## 협동 운반 (앞 범퍼)

`front_bumper` 1개 요청은 그리퍼 로봇 두 대(Leader · Follower)를 잡는다. PC A 와 B 의 `cooperative_transport:=true`로 켜고, 관제가 두 로봇과 예약을 확보하면 `/cooperative_transport`를 호출한다. 브리지는 두 로봇을 집결시킨 뒤 `/coop_cmd`로 Isaac 의 폐쇄사슬 운반을 요청하고 `/coop_result`를 받는다. 취소 · 실패 시 두 로봇의 정지를 확인하며, 정지가 확인되지 않은 로봇은 관제가 격리한다. RMF 모드는 기본으로 협동을 거절하고 L3-C(`cooperative:=true`)에서만 받는다. [협동 실행 계층](../isaacpjt/repair_shop/coop/README.md)

```mermaid
sequenceDiagram
    participant C as 관제
    participant R as RMF (L3-C 만)
    participant K as 협동 브리지
    participant I as Isaac 협동 실행기
    C->>C: front_bumper 접수 · 그리퍼 로봇 2대 · 구역 예약 · 재고 차감
    opt rmf · cooperative:=true
        C->>R: 두 대를 coop_stage_leader · follower 로 동시 이동
        R-->>C: 둘 다 도착 · 정지 확인
        C->>R: 협동 구역 잠금 → lane 닫힘 ack
    end
    C->>K: CooperativeTransport(task, leader, follower, 픽업 · 수령 · 복귀)
    K->>I: /coop_cmd (집결 → 운반 → 안착 → 퇴각)
    I-->>K: /coop_result
    K-->>C: success · 로봇별 정지 확인 · stock_at_pickup
    C->>C: (rmf) 위치 재동기화 · 구역 해제, 정지 미확인이면 격리
```
