# 🔧 정비소 어시스턴트 로봇 — 디지털 트윈 정비소 멀티 로봇 관제

> **ROKEY 10기 · 협동-3 · B조 2팀**
> **팀원:** 최은정 · 하상엽 · 유지환 · 정우현

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E) ![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420) ![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-5.1-76B900) ![Open-RMF](https://img.shields.io/badge/Open--RMF-L1~L3-0A7BBB) ![Python](https://img.shields.io/badge/Python-3.12-3776AB) ![Robot](https://img.shields.io/badge/Robot-Ridgeback%20%2B%20UR10e-008B8B)

**정비소 어시스턴트 로봇**은 Isaac Sim으로 만든 자동차 정비소 디지털 트윈에서 모바일 매니퓰레이터 3대(최대 6대 구성 지원)가 정비사에게 공구 · 부품 · 소모품을 가져다주고, 정비가 끝나면 작업대를 정리하는 다중 로봇 시스템입니다. 관제가 작업 배정 · 장소 예약 · 장비(리프트 · 차량) 동선 잠금 · 자동 대피를 맡고, 이동은 자체 예약 방식과 Open-RMF(L1 ~ L3) 중 하나를 골라 실행합니다. 관리자 GUI · 작업자 태블릿 웹 · SQLite DB까지 하나의 관제 흐름으로 연결합니다.

![정비소 지도와 로봇 도로망](docs/readme_assets/shop_map.png)

## 목차

1. [선정 배경과 기획 의도](#background)
2. [주요 기능](#features)
3. [시스템 설계](#architecture)
4. [작업 흐름과 안전 처리](#flow)
5. [지도 · 장소 · 교통망](#map)
6. [개발 환경과 사용 장비](#environment)
7. [설치](#install)
8. [실행](#run)
9. [패키지와 인터페이스](#interfaces)
10. [검증 · 한계](#test)
11. [팀 구성과 문서](#team)

<a id="background"></a>
## 1. 🎯 선정 배경과 기획 의도

정비 현장에서 정비사는 차량 앞을 떠나 공구를 찾고, 부품 창고와 판매대를 오가고, 끝난 뒤 작업대를 치우는 데 적지 않은 시간을 씁니다. 이 프로젝트는 정비사를 대체하지 않고, **정비사 주변의 운반 · 정리 업무를 여러 대의 로봇이 나눠 맡는 정비소**를 디지털 트윈으로 먼저 설계 · 검증하는 것을 목표로 합니다.

| 현장 문제 | 접근 | 확인할 지표 |
|---|---|---|
| 공구 · 부품을 가지러 자리를 비움 | 작업자 태블릿에서 품목 요청 → 로봇이 작업대 트레이까지 운반 | 요청 ~ 도착 시간, 정비사 이동 횟수 |
| 여러 로봇이 같은 통로 · 선반에 몰림 | 장소 예약(한 장소 = 한 로봇) · Open-RMF 교통 조율 · 2차선 도로망 | 대기 시간, 교착 발생 여부 |
| 차량 입출고 중 로봇과 충돌 위험 | 차량 동선 구역 잠금 · 로봇 자동 대피 · 거절 팝업 | 잠금 중 구역 진입 0건 |
| 로봇마다 할 수 있는 일이 다름 | 그리퍼 · 흡착 장착(`hardware`)과 품목 조건(`requires`)으로 배정 | 잘못된 배정 0건 |
| 무거운 범퍼는 한 대로 못 옮김 | 2대 협동 운반 (보관대 → 공용 거치대) | 협동 성공률 |

적용 후보는 소형 정비소 · 정비 교육장 · 부품 물류가 많은 서비스 센터입니다. 위 효과는 기획 목표이며, 실제 정비소의 시간 단축이나 경제성을 검증한 결과는 아닙니다.

<a id="features"></a>
## 2. 📌 주요 기능 (Key Features)

| 기능 | 구현 내용 |
|---|---|
| 작업 요청 · 배정 | 관리자 GUI · 작업자 웹 · CLI → 공통 관제 서비스. 품목 `requires`(gripper · suction)와 로봇 `hardware`가 맞고 배터리 기준 이상인 로봇에 자동 배정 · 지정 배정 |
| 작업장 세션 | 정비구역(리프트 1 · 2)별 세션 · 제어권 · 대기열. 운반 → 작업자 정비(ASSISTING) → 정리 · 회수 → 복귀 |
| 운반 스킬 | 공구정리대 · 판매대 · 부품창고에서 집기(`ManipTask` 스킬 `rack_pick` · `shelf_search_pick` · `stock_pick`), 작업대 트레이에 놓기 |
| 2대 협동 운반 | 범퍼 보관대 → 공용 범퍼 거치대. 관제가 2대를 배정 · 집결시키고 협동 실행기(Isaac)가 파지 · 운반 |
| 장비 · 동선 | 리프트 승강, 차량 입출고(정해진 경로 주행). 움직이는 동안 동선 구역을 잠그고 안의 로봇을 대피 자리로 옮김 |
| 이동 백엔드 | `reservations`(자체 장소 예약 · 기본) 또는 Open-RMF: L1 · L2 교통 조율, L3-A 구역 → lane closure, L3-B 입찰 배정, L3-C 협동 집결 |
| 주행 | 로봇별 Nav2(namespace) · AMCL · EKF · 정밀 정차(MoveTo `FINAL`) · 선택: 바퀴 오도메트리 + IMU + LiDAR ICP 센서 주행 |
| 팔 · 비전 | Isaac 팔 실행부(물리 파지) · 손목 D455 RGB-D + YOLO 검출 · 흡착 그리퍼 · 공구상자 몸통 파지 |
| 안전 처리 | 비상정지, 팔 정지 확인(`stopped`) 전 주행 금지, 실패 로봇 격리(QUARANTINED) · 해제, 기능 준비 여부(`capabilities.yaml`)로 미구현 작업 사전 거절 |
| 운영 화면 · 기록 | 관리자 PyQt GUI(로봇 카메라 3대 · 지도 · 로그 검색 · DB 통계), 작업자 태블릿 웹(rosbridge), SQLite 이력 · 재고 · 이벤트 |
| 멀티 PC 실행 | `up.launch.py` 한 줄 · 노트북 1 ~ 3대 배치(`deploy.yaml`) · Isaac 준비 확인 뒤 순서대로 기동 |

### 2-1. 로봇과 품목

| 로봇 | 장착 | 담당 |
|---|---|---|
| robot1 · robot2 | 2F-140 투핑거 그리퍼 | 공구상자 · 판매대 소모품 · 범퍼(2대 협동) 공급, 모든 정리 |
| robot3 | 흡착 그리퍼 | 부품창고 재고박스 소 · 대 공급, ASSIST(보닛) |
| robot4 (~ 6) | 흡착 (설정만) | `robots:=` 로 켬 · 5 · 6 은 `robots.yaml` · 충전소 · Isaac spawn 추가 필요 |

| 품목 | 가져오는 곳 | 로봇 | 시연 재고 |
|---|---|---|---:|
| 공구상자 A · B | 공구정리대 1 · 2 (각 A 2 · B 2) | gripper | 각 2 |
| 전구박스 · 엔진오일통 · 워셔액통 | 판매대 (선반 탐색) | gripper | 각 20 |
| 재고박스 소 · 대 | 부품창고 | suction | 각 20 |
| 앞 범퍼 | 범퍼 보관대 → 공용 거치대 | gripper 2대 협동 | 3 |

<a id="architecture"></a>
## 3. 🏗️ 시스템 설계 (System Architecture)

### 3-1. 전체 구성

```mermaid
flowchart LR
  subgraph UI["입력 · 표시"]
    GUI["관리자 GUI<br/>(PyQt)"]
    WEB["작업자 웹<br/>(태블릿 · rosbridge)"]
    CLI["CLI"]
  end
  subgraph CTRL["관제 repair_control"]
    OPS["작업 접수 · 세션<br/>배정 · 재고"]
    FSM["작업 FSM<br/>운반 · 대기 · 정리"]
    RES["장소 예약 · 구역 잠금<br/>자동 대피"]
    MV{{"이동 백엔드<br/>reservations / rmf"}}
    DB[("SQLite<br/>repair_database")]
  end
  RMF["선택 확장 · repair_openrmf<br/>Open-RMF schedule · dispatcher<br/>fleet adapter"]
  subgraph EXEC["실행부 (로봇별 namespace)"]
    NAV["/robotN/move_to<br/>Nav2 · EKF"]
    ARM["/robotN/manip_task<br/>/robotN/pick_place"]
    VIS["/vision/detect<br/>YOLO"]
    COOP["/cooperative_transport"]
    EQ["/lift_N · /car_N<br/>equipment_task"]
  end
  ISAAC["Isaac Sim 5.1<br/>정비소 · 로봇 · 리프트 · 차량"]
  GUI & WEB & CLI --> OPS
  OPS --> FSM --> MV
  FSM --> RES
  MV -->|기본 reservations| NAV
  MV -->|RMF 모드| RMF --> NAV
  FSM --> ARM & VIS & COOP
  RES --> EQ
  OPS & FSM --> DB
  NAV & ARM & COOP & EQ <--> ISAAC
  VIS <-->|손목 카메라| ISAAC
```

설계 원칙은 **기능 노드끼리 직접 통신하지 않고 반드시 관제를 거친다**입니다. 비전 결과도 관제가 받아 팔에 넘깁니다. 이름은 `repair_common/names.py`, 좌표 · 장소 · 구역은 `locations.yaml` 하나에서만 정의하고, 로봇은 namespace 1단(`/robot1/...`)으로 나눕니다. Isaac은 표준 ROS 메시지만 사용합니다.

### 3-2. 실행 배치 (멀티 PC)

```mermaid
flowchart LR
  subgraph A["GPU 노트북 A (RTX 5080)"]
    A1["sim: Isaac Sim<br/>장비 · 협동 브리지"]
    A2["nav: Nav2 × N"]
    A3["arm: 팔 작업 서버 × N"]
  end
  subgraph B["GPU 노트북 B (선택)"]
    B1["vision: YOLO Detect"]
  end
  subgraph O["관제 노트북"]
    O1["control: 관제 · DB<br/>관리자 GUI · 웹 서버<br/>(선택: repair_openrmf)"]
  end
  T["작업자 태블릿<br/>브라우저"]
  A <-->|"유선 LAN · DDS (ROS_DOMAIN_ID 136)"| O
  A <-->|카메라 토픽| B
  B <--> O
  T -->|"http · rosbridge"| O
```

| 배치 (`layout:=`) | GPU A | GPU B | 관제 노트북 |
|---|---|---|---|
| `solo` | 전부 | – | – |
| `two` (기본) | sim · nav · arm · vision | – | control |
| `three` | sim · nav · arm | vision | control |
| `three_nav` | sim · arm | vision · nav | control |
| `three_split` (로봇 4 ~ 6대) | sim · nav · arm (robot1~3) | vision · nav · arm (robot4~6) | control |

배치는 `repair_common/config/deploy.yaml` 에서 바꾸고, 각 PC는 `up.launch.py` 한 줄로 자기 역할만 켭니다 ([8. 실행](#run)).

<a id="flow"></a>
## 4. 🔄 작업 흐름과 안전 처리 (Logic Flow)

### 4-1. 전체 알고리즘 플로우차트

```mermaid
flowchart TD
  START(["요청 접수<br/>GUI · 작업자 웹 · CLI"]) --> PRE{"사전 검증 게이트<br/>ESTOP 아님 · capabilities 허용<br/>재고 · 단회 수량 제한 충족?"}
  PRE -->|미충족| REJECT(["요청 거절 / 대기열<br/>UNSUPPORTED · 재고 부족"])
  PRE -->|통과| TYPE{"요청 유형"}

  %% 1. 장비 제어 (차량 입출고 · 리프트)
  TYPE -->|장비 제어<br/>차량 · 리프트| EQ_ZONE["차량 경로 구역 계산<br/>(entrance · route · arc · lane)"]
  EQ_ZONE --> EQ_SAFE{"구역 내 · 진입 예정<br/>로봇 존재?"}
  EQ_SAFE -->|있음| EQ_EVAC["자동 대피 (refuge_*) · YIELDING<br/>차량 활성 구역(+0.75 m) 앞 정지 인터록"]
  EQ_EVAC --> EQ_LOCK["구역 잠금<br/>(RMF 시 lane_ack 확인)"]
  EQ_SAFE -->|없음| EQ_LOCK
  EQ_LOCK --> EQ_RUN["장비 액션 실행<br/>(/car_N · /lift_N)"]
  EQ_RUN --> EQ_DONE(["구역 잠금 해제 · 로봇 재개"])

  %% 2. 단일 로봇 공급 (투핑거 / 흡착)
  TYPE -->|단일 공급<br/>공구 · 소모품 · 재고박스| ALLOC{"로봇 배정<br/>requires = hardware<br/>CHARGING · 배터리 충족?"}
  ALLOC -->|가용 로봇 없음| WAIT_Q["대기열 대기 (ALLOCATING)"]
  WAIT_Q --> ALLOC
  ALLOC -->|배정 완료| NAV_PICK["픽업 지점 이동<br/>(장소 예약 / RMF · Nav2 충돌 회피)"]
  NAV_PICK --> PICK_KIND{"장착 · 품목 분기"}
  PICK_KIND -->|투핑거 robot1·2| GRIP_PICK["비전 인식 · 파지<br/>rack_pick / shelf_search_pick"]
  PICK_KIND -->|흡착 robot3| SUC_PICK["정면 · 상단 RGB-D 스캔<br/>stock_pick (최대 L+S 다중 포켓 적재)"]
  GRIP_PICK --> STOP_GATE{"팔 정지 확인<br/>stopped == True?"}
  SUC_PICK --> STOP_GATE
  STOP_GATE -->|미확인 · 결과 불확실| QUAR(["주행 금지 · 로봇 격리<br/>(QUARANTINED → 관리자 RELEASE)"])
  STOP_GATE -->|정지 확인| NAV_TRAY["작업대 이동 (lift_N_tray)<br/>하역 (PLACE)"]
  NAV_TRAY --> ASSIST["정비사 작업 대기 (ASSISTING)<br/>대기 칸 WAITING 또는 복귀"]
  ASSIST --> DONE_REQ["정비 완료 (/work/done)"]
  DONE_REQ --> CLEAN_TYPE{"회수 품목 판별"}
  CLEAN_TYPE -->|공구상자| RETURN_TOOL["공구상자 회수 → 공구정리대 반환"]
  CLEAN_TYPE -->|소모품 · 재고박스| WORKER_DISP["작업자 처리 (worker_disposed)"]
  RETURN_TOOL --> CHARGE_END(["충전소 복귀 (CHARGING)"])
  WORKER_DISP --> CHARGE_END

  %% 3. 2대 협동 범퍼 운반
  TYPE -->|2대 협동<br/>앞 범퍼| COOP_ALLOC["그리퍼 로봇 2대 배정<br/>(robot1 + robot2)"]
  COOP_ALLOC --> COOP_STAGE["Nav2 집결 (use_nav2: true)<br/>coop_stage_leader · follower"]
  COOP_STAGE --> COOP_LOCK["운반 경로 구역 잠금"]
  COOP_LOCK --> COOP_EXEC["AI · 마커 인식 → 60 Hz 폐쇄사슬<br/>협동 파지 · 운반 → 거치대 안착"]
  COOP_EXEC --> COOP_STOP{"양쪽 퇴각 · 정지 확인<br/>위치 재동기화 성공?"}
  COOP_STOP -->|실패 · 불확실| QUAR
  COOP_STOP -->|성공| COOP_RET(["구역 해제 · 주 통로 분리 경유<br/>시차 충전소 복귀 (charge_A · B)"])
```

### 4-2. 기본 작업 사이클

```mermaid
sequenceDiagram
  participant W as 작업자 (웹 · GUI)
  participant C as 관제
  participant R as 로봇 (주행 · 팔)
  W->>C: 작업 요청 (정비구역 · 품목)
  C->>C: 재고 확인 · 배정 (requires = hardware · 배터리)
  C->>R: move_to 가져올 곳 (예약 · RMF)
  C->>R: manip_task 집기 (rack_pick · shelf_search_pick · stock_pick)
  C->>R: move_to 작업대 앞 → 놓기 (트레이)
  C->>R: 작업장 대기 칸에서 대기 (WAITING)
  Note over W,C: 작업 상태 ASSISTING (정비사 정비 중)
  W->>C: 정비 완료
  C->>R: 같은 로봇이 회수 · 정리 (공구 → 정리대 · 나머지 → 쓰레기통)
  C->>R: 충전소 복귀 (CHARGING)
```

| 작업 상태 | 의미 |
|---|---|
| PREPARING · ALLOCATING | 접수 · 배정할 로봇 대기 |
| WORKING | 운반 · 회수 중 |
| ASSISTING | 부품은 트레이에, 정비사 작업 중 (로봇은 대기 칸 또는 복귀) |
| SUCCESS · FAILED · CANCELED | 종료 |

| 로봇 상태 | 의미 |
|---|---|
| CHARGING | 충전소 대기 = 배정 가능 (배터리 기준 이상) |
| MOVING · DETECTING · PICKING · PLACING | 작업 중 |
| WAITING · YIELDING | 대기 칸 대기 · 차량 동선에서 대피 중 |
| BLOCKED · FAILED · ESTOP · OFFLINE | 진행 없음 · 작업자 확인 필요 · 비상정지 · 서버 안 보임 |

정비구역마다 진행 중 작업은 한 건이고, 대기 칸이 모자라면 그 로봇은 운반 뒤 복귀하고 회수는 다시 배정합니다. 실행부가 아직 지원하지 않는 스킬 · 기능은 `capabilities.yaml` 에서 꺼 두면 관제가 배정 · 이동 · 재고 차감 전에 `UNSUPPORTED` 로 거절합니다. 현재 실기(`real`) 프로필은 `rack_pick` · `stock_pick` · 협동 운반만 켜져 있고, 판매대 탐색 · 정리 · ASSIST · 범퍼 폐기 · 자동 대피는 관제 구현을 마친 뒤 실행부 연결을 기다리는 상태입니다 (fake 프로필은 전부 켜짐).

### 4-3. 장비 동선 잠금과 자동 대피

차량은 Nav2 없이 정해진 경로로 달리고 로봇을 피하지 않으므로, **동선 안전은 관제 책임**입니다.

1. 입출고 명령 → 그 차량 경로의 구역(`vehicle_entrance` · `vehicle_route_liftN` · `vehicle_arc_liftN` · `lane_liftN`)을 계산
2. 구역 안 · 진입 예정 로봇을 대피 자리(`refuge_*`)로 이동 (작업 스레드는 단계 경계에서 일시정지 · YIELDING)
3. 대피가 확인되면 구역을 잠그고 차량 출발 · RMF 모드면 해당 lane closure 확인(`lane_ack`) 뒤 출발
4. 도착하면 잠금 해제 → 로봇 원위치 복귀 · 작업 재개

팔을 들고 있거나 격리된 로봇처럼 옮길 수 없으면 명령을 거절하고 "어느 로봇을 옮겨 주세요"를 띄웁니다. 자동 대피는 `capabilities.yaml` `features.evacuation` 으로 켜며(fake 프로필은 켜짐), 꺼져 있으면 2단계 대신 거절 팝업으로 동작합니다.

### 4-4. 2대 협동 범퍼 운반

관제(또는 RMF L3-C)가 그리퍼 로봇 2대를 배정해 범퍼 보관대 앞 집결 자리(`coop_stage_leader` · `follower`)로 보내고, 경로 구역(서쪽 통로 · 큰 길 · 거치대)을 잠근 뒤 협동 실행기에 넘깁니다. 실행기는 AI 범퍼 포착 → 마커 인식 파지 → 옆걸음 운반 → 공용 거치대 안착을 수행하고, 관제는 두 로봇의 정지 확인 · 위치 재동기화로 끝을 처리합니다.

### 4-5. 실패 처리 원칙

| 상황 | 처리 |
|---|---|
| 재고 부족 · 맞는 로봇 없음 · 기능 미준비 | 접수 단계에서 거절 (움직이지 않음) · 대기열 |
| 이동 실패 · 시간 초과 | 재시도 간격 후 재시도, 초과하면 그 로봇 FAILED · 작업 실패 처리 |
| 팔 작업 시간 초과 (240 s) | 번역 서버가 `stop` 전송 → 20 s 안에 정지 확인. **정지 확인(`stopped`)이 없으면 주행 금지** |
| 팔 · 협동 결과 불확실 | 로봇 격리(QUARANTINED) → 작업자 확인 후 관리자 GUI "격리 해제"(`RELEASE`) |
| 비상정지 (GUI · 웹 · CLI) | 새 명령 차단, 진행 중 액션 취소, 해제 후 같은 단계부터 재개 |
| 서버 연결 끊김 | OFFLINE 표시 · 배정 제외 |

소프트웨어 정지와 시뮬레이션 검증은 안전 인증된 보호장치를 대체하지 않습니다.

<a id="map"></a>
## 5. 🗺️ 지도 · 장소 · 교통망

맨 위 그림은 `python3 extensions/repair_openrmf/tools/render_shop_map.py` 로 저장소 설정에서 그대로 그린 것입니다.

| 구역 | 로봇 정차 지점 (`locations.yaml`) |
|---|---|
| 판매대 (오른쪽 아래) | `retail_shelf` · `retail_shelf_wait` · `retail_shelf_search_start` |
| 부품창고 (왼쪽 선반) | `stock` · `stock_wait` |
| 범퍼 보관대 (왼쪽 위) | `coop_stage_leader` · `coop_stage_follower` |
| 공구정리대 1 · 2 | `tool_rack` · `tool_rack_2` |
| 정비구역 1 · 2 | `lift_N_tray`(리프트 - 작업대 - 로봇) · `lift_N_wait` · `lift_N_bonnet` · `lift_N_pour` |
| 공용 범퍼 거치대 | `bumper_rack_park_1` · `bumper_rack_park_2` (정비구역 1 대기 칸 겸용) |
| 쓰레기통 · 충전소 · 대피 | `waste` · `waste_wait` · `charge_A ~ D` · `refuge_west` · `refuge_east` |

- **가운데 큰 길 2차선**: 차량 길 위에 우측통행 일방 차선 두 줄(아래 → 동쪽, 위 ← 서쪽)과 차선 변경 사다리를 두고, 목적지는 짧은 양방향 진입로로 연결합니다. 충전소는 남쪽 차선에 빗 구조로 붙어 바로 합류합니다.
- **검사**: `rmf_graph` 가 RMF · Nav2 와 같은 충돌 지도(`shop_collision`)에서 모든 lane 의 로봇 외접원(0.688 m = Nav2 footprint 1.04 × 0.84 m + 0.02 m) 여유와, 충전소에서 모든 지점까지 왕복 가능한지를 확인합니다.
- **구역**: 차량 큰 길 · 회전 구간을 나눠, 차가 움직여도 정비구역 대기 자리는 잠기지 않게 했습니다.
- 주황색 점(`status: provisional`)은 장면 구조물에서 추정한 좌표이며, 실측으로 확정하면 값만 바꿉니다.

<a id="environment"></a>
## 6. 💻 개발 환경과 사용 장비

| 구분 | 구성 |
|---|---|
| OS / ROS | Ubuntu 24.04 / ROS 2 Jazzy (`rmw_fastrtps_cpp` · 유선 whitelist) |
| 시뮬레이션 | NVIDIA Isaac Sim 5.1 (내장 ROS 2 브리지), PhysX 물리 파지 |
| 주행 | Nav2 · AMCL · robot_localization EKF · rtabmap ICP 오도메트리(선택) |
| 교통 · 배정 | Open-RMF (traffic schedule · dispatcher · fleet adapter `repair_rmf`) |
| 인식 | Ultralytics YOLO (Segmentation) · 손목 RGB-D 3D 위치 |
| 관제 · 화면 | Python 3.12 · PyQt5 관리자 GUI · HTML/JS 작업자 웹 + rosbridge |
| DB | SQLite (스키마 v10 · 작업 · 로봇 · 재고 · 이벤트, RMF 선택 시 요청 원장) |
| 형상 관리 | GitHub · 이슈 번호 브랜치 · PR 리뷰 · `experiments/` 실행 기록 |

| 장비 (시뮬레이션) | 수량 | 용도 |
|---|---:|---|
| Clearpath Ridgeback + UR10e | 3 (설정 최대 6) | 모바일 매니퓰레이터 |
| Robotiq 2F-140 / 흡착 그리퍼 | 2 / 1 | 공구상자 · 소모품 · 범퍼 / 재고박스 |
| 손목 RealSense D455 · 전방 D455 · 2D LiDAR | 로봇당 1 | 물체 인식 · 주행 카메라 · 측위 |
| 차량 리프트 · 차량(Sonata) | 2 · 2 | 정비구역 · 입출고 |

| 실행 장비 (실물) | 수량 | 용도 |
|---|---:|---|
| GPU 공용 노트북 (RTX 5080 16 GB) | 2 | Isaac Sim · 주행 · 팔 / 비전 분리 |
| 관제 노트북 | 1 | 관제 · DB · 관리자 GUI · 웹 서버 · RMF |
| 태블릿 | 1 ~ | 작업자 웹 |
| 유선 LAN (2.5 GbE) | – | DDS · 카메라 토픽 |

<a id="install"></a>
## 7. 📦 설치 (Installation)

System V2의 격리 빌드는 `./run.sh build`로 실행합니다. `./run.sh check`는 소스와 설정을 점검하며, OpenUSD가 있는 Python에서 `./run.sh check --usd`로 기본 장면의 로컬 의존성을 검사합니다. `./run.sh system --robots 3 --domain 141`은 단일 PC 통합 배치입니다. 분산 실행은 `--host gpu_a`와 `--host control`을 같은 도메인에서 사용합니다. 실증 상태와 필요한 입력은 [System V2 검증](docs/refactor_v2/VALIDATION.md)을 참고하세요.


전체 절차와 문제 해결은 [환경 세팅](docs/SETUP.md)을 따릅니다.

```bash
# ROS 패키지 — 모든 PC
sudo apt install python3-colcon-common-extensions python3-pytest python3-yaml python3-pyqt5 python3-vcstool \
  ros-jazzy-nav2-msgs ros-jazzy-rosbridge-server
# Isaac · 주행 PC 추가
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-robot-localization

mkdir -p ~/3rd_project_ws/src && cd ~/3rd_project_ws/src
git clone https://github.com/CHOI-510/rokey10_b2_3rd_project.git repair_project
cd repair_project && ./test.sh                 # 빌드 전에도 되는 단위 테스트
source setup_env.sh a                          # 기본 빌드(repair_openrmf 제외) + ROS 도메인 136 (혼자면 local 추가)
```

- Isaac Sim 5.1 은 `~/isaacsim` (다르면 `ISAAC_DIR`). Isaac 터미널에는 시스템 ROS 를 source 하지 않습니다 (`run_isaac.sh` 가 환경을 정리).
- Open-RMF를 사용할 PC는 의존성을 준비한 후 `source setup_env.sh b rmf`로 확장을 포함해 빌드합니다. 로컬 DDS 설정은 `source setup_env.sh b local rmf`를 사용합니다. [Open-RMF 실행 절차](extensions/repair_openrmf/RMF_RUNBOOK.md)
- Open-RMF fleet adapter 는 별도 저장소 `repair_rmf` (`repair.repos` · pin 은 `extensions/repair_openrmf/config/rmf_policy.yaml`).
- 장면 · 에셋 USD 는 Git, YOLO 가중치(`.pt`)는 팀 드라이브에서 받습니다.
- 인터페이스(`repair_interfaces`)가 바뀌면 모든 PC 에서 `rm -rf build install log` 후 다시 빌드합니다.

<a id="run"></a>
## 8. 🚀 실행 (How to Run)

[최종 시연 실행 가이드](docs/handoff/FINAL_DEMO_RUNBOOK.md)에서 Draft 검증 상태와 단독·분산 기동 절차를 확인하세요.

### 8-1. 노트북 한 대 · Fake (먼저 권장)

```bash
ros2 launch repair_bringup up.launch.py layout:=solo use_fake:=true isaac:=false
# 또는 기존: ros2 launch repair_bringup fake_all.launch.py equipment:=true
```

주행 · 팔 · 비전 · 장비를 fake 로 띄우고 관제 · 관리자 GUI · 웹(`http://<IP>:8080`)을 엽니다. Fake 는 인터페이스와 흐름을 확인하는 용도이며 실제 주행 · 파지 성공을 뜻하지 않습니다.

### 8-2. 멀티 PC 통합 (PC 마다 한 줄)

```bash
# GPU 노트북 A — Isaac + 장비 + 주행 + 팔 (+ 비전)
ros2 launch repair_bringup up.launch.py layout:=two host:=gpu_a
# 관제 노트북 — 관제 + DB + 관리자 GUI + 작업자 웹 (RMF 는 move_backend:=rmf)
ros2 launch repair_bringup up.launch.py layout:=two host:=ops web:=true
# 비전을 GPU B 로 나눌 때
ros2 launch repair_bringup up.launch.py layout:=three host:=gpu_b
```

`up.launch.py` 는 Isaac · 장비 · 관제를 먼저 띄우고, `wait_ready` 가 `/clock` 과 로봇별 `/robotN/scan` 을 확인한 뒤 Nav2 · 팔 서버 · 비전을 켭니다. 모든 PC 는 같은 `robots:=` · `ROS_DOMAIN_ID` 를 씁니다. Isaac 을 따로 켜려면 `isaac:=false` 후 `isaacpjt/repair_shop/run_isaac.sh`.

| 주요 인자 | 기본 | 설명 |
|---|---|---|
| `layout` · `host` | `two` · IP 자동 | `deploy.yaml` 배치와 이 PC |
| `robots` | `robots.yaml` active | 예: `robot1,robot2,robot3,robot4` |
| `move_backend` | `reservations` | `rmf` 면 Open-RMF (`rmf.launch.py` 포함) |
| `use_fake` · `isaac` | `false` · `true` | Isaac 없이 fake · Isaac 동시 실행 |
| `cooperative_transport` | `false` | 협동 범퍼 브리지 |
| `sensor_odom` · `lidar_icp` | `false` | 센서 기반 주행 (실험) |
| `real_mode` | `false` | `true` 면 추정(`provisional`) 좌표 이동 거절 · 정차 위치 실측 확정 뒤 켬 |

기본 시연은 `reservations` + Nav2를 사용합니다. 관제 PC는 `source setup_env.sh b`로 기본 빌드합니다. RMF 연구·데이터 수집은 의존성을 준비하고 `source setup_env.sh b rmf`로 확장을 빌드한 뒤 `up.launch.py`에 `move_backend:=rmf`를 지정합니다. 공통 FSM과 배정·예약·장비 인터락·협동·정지·복구는 두 경로 모두 `repair_control`을 사용합니다.

RMF 세부 단계(`zone_lanes` · `allocator:=rmf_bid` · `cooperative`)는 [RMF 실행](extensions/repair_openrmf/RMF_RUNBOOK.md)을 봅니다.

### 8-3. 운영 화면

![관리자 GUI](docs/readme_assets/admin_gui.png)

관리자 GUI: 로봇 3대 카드와 카메라(주행 · 손목 자동 전환), 상단 장비 경고 띠, 지도(lane · 닫힌 lane · 구역 · 대피 자리), 작업 · 정비구역 · 재고 · 운영 상태 탭, 로그 누적 · 검색, 작업 요청 · 운영 명령 · 소환 · 장비 조작. (그림은 데모 데이터)

![DB · 통계](docs/readme_assets/admin_db.png)

DB · 통계 화면: KPI, 작업 결과 원형 차트, 재고 막대(최소치 표시), 로봇별 참여, 테이블 브라우저 · CSV 저장 (DB 는 읽기 전용으로 엽니다).

작업자 웹은 관제 PC 의 `http://<IP>:8080` 을 태블릿에서 열며, ROS 없이 `?demo=1` 로 화면만 미리 볼 수 있습니다.

### 8-4. CLI

```bash
ros2 run repair_control cli status                       # 로봇 · 작업 · 장비 · 재고
ros2 run repair_control cli inventory apply-demo         # 시연 재고 반영
ros2 run repair_control cli request toolbox_A engine_oil # 작업 요청 (자동 배정)
ros2 run repair_control cli done T001                    # 정비 완료 → 회수 · 정리
ros2 run repair_control cli equip car_1 enter lift_1     # 차량 입고 (동선 잠금 · 대피 · equipment.yaml)
ros2 run repair_control cli estop on                     # 비상정지 (해제 off)
ros2 run repair_database db_report                       # DB 요약
```

<a id="interfaces"></a>
## 9. 📡 패키지와 인터페이스

```text
repair_project/
├── repair_interfaces/   # msg · srv · action (MoveTo · ManipTask · PickPlace · CooperativeTransport · EquipmentTask …)
├── repair_common/       # 이름 · 설정(locations · robots · inventory · capabilities · deploy) · 공통 지도 데이터
├── repair_control/      # 관제: 접수 · 세션 · 배정 · FSM · 예약 · 구역 잠금 · 대피 · 협동 · 기본 이동(reservations) · 백엔드 주입
├── repair_openrmf/      # 선택 확장: Open-RMF backend · graph · 원장 · 검증
├── repair_database/     # SQLite 저장 · 리포트
├── repair_gui/          # 관리자 PyQt GUI (관제 · DB 통계)
├── repair_web/          # 작업자 웹 (rosbridge)
├── repair_navigation/   # MoveTo 서버 · Nav2 파라미터 · 지도 · 센서 주행
├── repair_manipulator/  # PickPlace · ManipTask 번역 서버 · 협동 브리지
├── repair_vision/       # Detect 서버 (YOLO)
├── repair_equipment/    # 리프트 · 차량 서버 (fake · Isaac bridge)
├── repair_bringup/      # up.launch (멀티 PC) · PC별 · fake · 선택 백엔드 연결
├── isaacpjt/            # Isaac Sim 장면 · 로봇 · 팔 · 협동 · 흡착 실행부
├── tools/               # 실험 기록 · 검증 스크립트 · 문서 그림
├── experiments/         # 실행 기록 (보고서 · 측정 · 재현)
└── docs/                # 설계 · 인터페이스 · 실행 문서
```

| 이름 | 타입 | 호출자 → 서버 |
|---|---|---|
| `/work/request` · `/work/done` · `/work/cancel` | Service | GUI · 웹 · CLI → 관제 |
| `/ops/command` | OpsCommand (Service) | SUMMON · REQUEST · WAIT · CLEANUP · ASSIST · RETURN_HOME · RELEASE |
| `/equipment/command` · `/control/estop` | Service | GUI · 웹 · CLI → 관제 |
| `/control/status` | SystemStatus (Topic) | 관제 → GUI · 웹 · CLI |
| `/robotN/move_to` | MoveTo (Action) | 관제 · RMF adapter → 주행 |
| `/robotN/manip_task` · `/robotN/pick_place` | ManipTask · PickPlace (Action) | 관제 → 팔 (결과 `stopped` = 팔 정지 확인) |
| `/vision/detect` | Detect (Service) | 관제 → 비전 |
| `/cooperative_transport` | CooperativeTransport (Action) | 관제 → 협동 브리지 |
| `/<장비>/equipment_task` | EquipmentTask (Action) | 관제 → 장비 서버 |
| `/task_api_requests` · `/repair_rmf/*` | RMF | 관제 ↔ Open-RMF (RMF 모드) |

필드 · namespace · Isaac 표준 토픽 계약은 [INTERFACES.md](docs/INTERFACES.md)를 기준으로 합니다.

<a id="test"></a>
## 10. 🧪 검증 · 한계

| 단계 | 내용 | 실행 |
|---|---|---|
| 단위 | 배정 · FSM · 예약 · 구역 · 대피 · 협동 · RMF 지도 · 설정 일관성 · DB · GUI 로직 (316 passed) | `./test.sh` |
| Fake | ROS 노드를 띄우고 fake 주행 · 팔 · 비전 · 장비로 한 사이클 | `./test.sh --smoke` |
| Isaac | Isaac Sim 물리 · 센서로 주행 · 파지 · 장비 | `experiments/` 실행 기록 |

모든 변경은 `tools/experiment/record_run.py` 로 실행 ID · 환경 · 명령 · 결과를 남기고 한국어 보고서를 붙입니다 ([experiments](experiments/README.md)). 기능별 **구현 완료 / 실제 검증 완료 / 미검증**은 [로드맵 「지금까지」](docs/ROADMAP.md#지금까지) 표 하나에 모읍니다.

| 문제 | 개선 |
|---|---|
| 여러 로봇이 통로 · 선반에서 엉킴 | 장소 예약 + 대기 지점, Open-RMF 교통 조율, 우측통행 2차선 도로망 |
| 차량과 로봇 동선 겹침 | 구역 잠금 · 자동 대피 · RMF lane closure, 큰 길 / 회전 구간 분리 |
| 팔이 멈췄는지 모르고 주행 | 팔 결과 `stopped` 계약 · 정지 확인 전 주행 금지 · 격리 / 해제 |
| 실행부가 아직 못 하는 작업을 관제가 보냄 | `capabilities.yaml` 사전 거절 · fake 프로필 분리 |
| 맵 변경마다 좌표 · lane 이 깨짐 | 정비소 좌표 배치 도구 · `rmf_graph` 충돌 지도 검사 · 왕복 도달 검사 |
| 실행 터미널이 너무 많음 | `up.launch.py` 한 줄 · Isaac 준비 게이트 · 배치 파일 |

**한계**: 실제 검증의 최고 수준은 Isaac Sim 시뮬레이션이며 실물 로봇 검증은 없습니다. 새 지도 좌표의 실주행 정차, RMF 실주행, 협동 운반의 관제 → 실행기 전체 사이클, 신규 ManipTask 스킬의 실행부 연결, `up.launch.py` 의 실기 기동은 통합 시험 단계입니다. Fake · 단위 통과를 실제 작업 성공으로 해석하지 않습니다.

<a id="team"></a>
## 11. 👥 팀 구성과 문서

| 역할 | 담당 | 주요 업무 | 참여 패키지 |
|---|---|---|---|
| 관제 · 통합 (팀장) | 최은정 | 시스템 설계, 관제 · FSM · Open-RMF, DB, 관리자 GUI · 작업자 웹, 멀티 PC 실행, 통합 · 검증 | `repair_control` · `repair_interfaces` · `repair_common` · `repair_database` · `repair_gui` · `repair_web` · `repair_bringup` |
| 환경 · Isaac | 하상엽 | 정비소 장면 · 에셋 · 로봇 스폰, 리프트 · 차량 장비 | `isaacpjt` · `repair_equipment` |
| 팔 · 비전 | 유지환 | 팔 실행부 · 물리 파지 · 흡착, YOLO 학습 · 검출, 협동 범퍼 운반 | `repair_manipulator` · `repair_vision` · `isaacpjt` |
| 주행 | 정우현 | Nav2 · 측위 · 정밀 정차 · 센서 주행 · 지도 | `repair_navigation` · `isaacpjt` |

참여 패키지는 독점 소유가 아닌 주 개발 범위입니다. 모든 변경은 기능 브랜치와 PR 로 통합했습니다.

| 문서 | 내용 |
|---|---|
| [SETUP](docs/SETUP.md) | 설치 · 빌드 · 실행 |
| [ARCHITECTURE](docs/ARCHITECTURE.md) | 노드 · 데이터 흐름 · 설계 결정 |
| [INTERFACES](docs/INTERFACES.md) | 메시지 · 서비스 · 액션 계약 |
| [OPS_CONFIG](docs/OPS_CONFIG.md) | 운영 설정 (장소 · 품목 · 재고 · capabilities) |
| [RMF_RUNBOOK](extensions/repair_openrmf/RMF_RUNBOOK.md) | Open-RMF 단계별 실행 |
| [EQUIPMENT](docs/EQUIPMENT.md) | 리프트 · 차량 · 동선 잠금 |
| [DATABASE](docs/DATABASE.md) | DB 스키마 · 리포트 |
| [TESTING](docs/TESTING.md) · [experiments](experiments/README.md) | 시험과 실행 기록 |
| [ROADMAP](docs/ROADMAP.md) | 구현 · 검증 상태와 남은 일 |
| [CONTRIBUTING](CONTRIBUTING.md) | 브랜치 · PR · 협업 규칙 |

### 관련 저장소

| 저장소 | 활용 |
|---|---|
| [협동-1 프로젝트](https://github.com/CHOI-510/rokey10_b1_1st_project) | ROS 2 관제 · 통합 구조 경험 |
| [협동-2 ToolMate](https://github.com/CHOI-510/rokey10_b1_2nd_project) | 관제 FSM · 운영 화면 · 실패 처리 원칙 |
| `repair_rmf` | Open-RMF fleet adapter (별도 저장소) |

---
**정비소 어시스턴트 로봇 | ROKEY 10기 B-2 | 협동-3 프로젝트**
