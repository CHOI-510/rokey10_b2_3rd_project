# 🔧 정비소 어시스턴트 로봇 — 디지털 트윈 정비소 멀티 로봇 관제

> **ROKEY 10기 · 협동-3 · B조 2팀**
> **팀원:** 최은정 · 하상엽 · 유지환 · 정우현

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E) ![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420) ![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-5.1%20(60Hz)-76B900) ![Open-RMF](https://img.shields.io/badge/Open--RMF-L1~L3-0A7BBB) ![Python](https://img.shields.io/badge/Python-3.12-3776AB) ![Robot](https://img.shields.io/badge/Robot-Ridgeback%20%2B%20UR10e-008B8B)

**정비소 어시스턴트 로봇**은 Isaac Sim 5.1(60 Hz 물리)으로 만든 자동차 정비소 디지털 트윈에서 모바일 매니퓰레이터 3대(최대 6대 구성 지원)가 정비사에게 공구상자 · 판매 소모품 · 재고박스 · 앞 범퍼(2대 협동)를 가져다주고, 정비가 끝나면 작업대 공구상자를 회수·반납하는 다중 로봇 시스템입니다. 관제가 작업 배정 · 장소 예약 · 장비(리프트 · 차량) 동선 잠금 및 정지 인터록 · 자동 대피를 맡고, 이동은 자체 예약(`reservations` + Nav2)과 Open-RMF(선택 확장) 중 하나를 골라 실행합니다. 관리자 PyQt HMI · 작업자 태블릿 웹 · SQLite DB까지 하나의 관제 흐름으로 연결합니다.

![정비소 지도와 로봇 도로망](docs/readme_assets/shop_map.png)

## 목차

- [시연 (60 Hz 실물리 E2E)](#demo)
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

<a id="demo"></a>
## 🎬 시연 (60 Hz 실물리 E2E)

모든 시연은 **시연용 임시 우회 코드 없이** 정식 `reservations` + `Nav2` + `60 Hz` Isaac Sim GUI + 관리자 PyQt HMI 통합 환경에서 완주한 실물리 기록입니다 ([검증 보고서](experiments/v2_clean_60hz_e2e/run_20261220T032219459053Z_dbwlghks321-MS-7D77_v2_clean_60hz_e2e_85cf7f61/report.md)). 아래 GIF는 장시간 실물리 주행·조작 영상을 빠르게 볼 수 있도록 배속 편집했습니다.

<!-- 대표 전체 시연 MP4(56초): PR 편집창에 정비소_어시스턴트_제출용_시연_github_under10mb.mp4 를 드래그앤드롭해 생성된 https://github.com/user-attachments/assets/... URL을 이 줄에 붙여넣으면 인라인 플레이어로 자동 표시됩니다. -->

### ① 차량 입고 · 공구상자 공급 & 차량 경로 정지 인터록

리프트 2 차량 입고 중 `robot1`이 차량 활성 구역(`+0.75 m`) 앞에서 대기한 뒤, 입고 완료와 동시에 공구정리대로 이동해 공구상자 A를 파지·적재하고 리프트 1 작업대에 안착시킨 뒤 충전소로 복귀합니다 (`28x` 배속).

![차량 입고 및 공구상자 공급 인터록 탑뷰](docs/readme_assets/demo_vehicle_toolbox_interlock.gif)

| 리프트 1 차량 입고 (유도선) | 공구상자 비전 파지 (`robot1`) | 작업대 트레이 안착 (`robot1`) |
| --- | --- | --- |
| ![리프트 1 유도선을 따라 입고하는 차량](docs/readme_assets/shot_01_vehicle_enter.jpg) | ![공구정리대에서 공구상자를 집어 포켓에 적재하는 모습](docs/readme_assets/shot_02_toolbox_pick.jpg) | ![리프트 1 작업대 트레이에 공구상자를 내려놓는 모습](docs/readme_assets/shot_02_toolbox_place.jpg) |

### ② 전구상자 공급 + 공구상자 정리(랜덤 셔플) & 다중 로봇 충돌 회피

`robot2`의 리프트 2 전구상자 공급과 `robot1`의 리프트 1 공구상자 정리(`CLEANUP`, 작업대 랜덤 셔플 후 공구상자만 회수)를 동시에 실행해 주 통로에서 충돌 회피(`최소 간격 0.92 m`)하며 각 공정을 완료합니다 (`20x` 배속).

![다중 로봇 전구상자 공급 및 공구상자 정리 충돌 회피 탑뷰](docs/readme_assets/demo_multi_robot_avoidance.gif)

| 판매대 전구상자 파지 (`robot2`) | 작업대 공구상자 회수 · 정리 (`robot1`) |
| --- | --- |
| ![판매대 선반에서 전구상자를 윗면 관측 후 파지하는 모습](docs/readme_assets/shot_03_retail_pick.jpg) | ![리프트 1 작업대에서 랜덤 직립 배치된 공구상자를 회수하는 모습](docs/readme_assets/shot_03_cleanup_return.jpg) |

### ③ 흡착 로봇 `L×1 + S×1` 다중 포켓 적재 · 연속 하역

`robot3`(4컵 진공 흡착)가 부품창고에서 RGB-D 스캔으로 대형(L)·소형(S) 재고박스를 한 번에 포켓에 다중 적재한 뒤, 리프트 1 작업대 트레이에 연속 호 궤적으로 하역합니다 (`16x` 배속 하이라이트).

![흡착 로봇 L+S 다중 포켓 적재 및 연속 하역](docs/readme_assets/demo_suction_multibox.gif)

| 포켓 `L + S` 동시 적재 (`robot3`) | 리프트 1 작업대 연속 하역 (`robot3`) |
| --- | --- |
| ![파란 L박스와 노란 S박스를 포켓에 동시 적재한 모습](docs/readme_assets/shot_04_suction_pocket.jpg) | ![S박스 하역 후 이어서 L박스를 작업대에 내려놓는 모습](docs/readme_assets/shot_04_suction_unload.jpg) |

### ④ 2대 협동 앞 범퍼 운반 (`use_nav2: true`)

`robot1` · `robot2`가 Nav2로 범퍼 보관대 집결 지점에 모인 뒤, AI 분할·마커 인식으로 앞 범퍼 양쪽을 파지해 60 Hz 폐쇄사슬 대형으로 공용 거치대에 안착(`오차 3.0 mm`, `기울기 0.0°`)하고 주 통로 분리 경유지로 충전소에 복귀합니다 (`20x` 배속).

![2대 협동 앞 범퍼 운반 탑뷰](docs/readme_assets/demo_coop_bumper.gif)

| 2대 폐쇄사슬 협동 운반 | 공용 범퍼 거치대 정밀 안착 |
| --- | --- |
| ![두 로봇이 앞 범퍼를 수평 유지하며 운반하는 모습](docs/readme_assets/shot_05_coop_carry.jpg) | ![공용 범퍼 거치대에 앞 범퍼를 안착시키는 모습](docs/readme_assets/shot_05_coop_place.jpg) |

---

<a id="background"></a>
## 1. 🎯 선정 배경과 기획 의도

정비 현장에서 정비사는 차량 앞을 떠나 공구를 찾고, 부품 창고와 판매대를 오가고, 끝난 뒤 작업대를 치우는 데 적지 않은 시간을 씁니다. 이 프로젝트는 정비사를 대체하지 않고, **정비사 주변의 운반 · 정리 업무를 여러 대의 로봇이 나눠 맡는 정비소**를 디지털 트윈으로 먼저 설계 · 검증하는 것을 목표로 합니다.

| 현장 문제 | 접근 | 확인할 지표 |
|---|---|---|
| 공구 · 부품을 가지러 자리를 비움 | 작업자 태블릿에서 품목 요청 → 로봇이 작업대 트레이까지 운반 | 요청 ~ 도착 시간, 정비사 이동 횟수 |
| 여러 로봇이 같은 통로 · 선반에 몰림 | 장소 예약(한 장소 = 한 로봇) · 병목 구간 토큰 · Nav2 충돌 회피 · 2차선 도로망 | 대기 시간, 최소 로봇 간격, 교착 여부 |
| 차량 입출고 중 로봇과 충돌 위험 | 차량 동선 구역 잠금 · `+0.75 m` 정지 인터록 · 로봇 자동 대피 | 잠금 중 구역 진입 0건 |
| 로봇마다 할 수 있는 일이 다름 | 그리퍼 · 흡착 장착(`hardware`)과 품목 조건(`requires`)으로 배정 | 잘못된 배정 0건 |
| 무거운 범퍼는 한 대로 못 옮김 | 2대 협동 운반 (Nav2 집결 → 60 Hz 폐쇄사슬 운반 → 거치대 안착) | 협동 성공률, 거치 오차 |

적용 후보는 소형 정비소 · 정비 교육장 · 부품 물류가 많은 서비스 센터입니다. 위 효과는 기획 목표이며, 실제 정비소의 시간 단축이나 경제성을 검증한 결과는 아닙니다.

<a id="features"></a>
## 2. 📌 주요 기능 (Key Features)

| 기능 | 구현 내용 |
|---|---|
| 작업 요청 · 배정 | 관리자 GUI · 작업자 웹 · CLI → 공통 관제 서비스. 품목 `requires`(gripper · suction), 단회 수량 제한, 로봇 `hardware`와 배터리 기준을 검증해 자동 배정 · 지정 배정 |
| 작업장 세션 · 정리 | 정비구역(리프트 1 · 2)별 세션 · 인계 이력 · 대기열. 공급 후 충전소 복귀, `CLEANUP` 요청 시 작업대 랜덤 셔플 후 **공구상자만 회수·반납**(나머지 품목은 `worker_disposed` 처리) |
| 운반 스킬 | 공구정리대(`rack_pick`) · 판매대 3종 단건(`retail_pick`, 윗면 관측) · 부품창고 S/L 다중 적재(`stock_pick`), 작업대 트레이 빈자리 스캔 안착 |
| 2대 협동 운반 | 범퍼 보관대 → 공용 범퍼 거치대(`lift_1` 검증). `use_nav2: true`로 Nav2 집결 후 60 Hz 폐쇄사슬 대형 운반 · 안착 · 시차 충전소 복귀 |
| 장비 · 동선 | 리프트 승강, 차량 입출고(바닥 유도선 표시 · 정해진 경로 주행). 동선 구역 잠금 + `+0.75 m` 차량 경로 정지 인터록 + 구역 내 로봇 자동 대피 |
| 이동 백엔드 | `reservations`(자체 장소 예약 · 병목 구간 토큰 · 기본) 또는 Open-RMF 선택 확장(`extensions/repair_openrmf`) |
| 주행 | 로봇별 Nav2(namespace) · AMCL · EKF · 정밀 정차(MoveTo `FINAL`) · 바퀴 오도메트리 + IMU + LiDAR ICP 센서 주행 + 전방 RGB-D/YOLO 보조 감속 |
| 팔 · 비전 | 60 Hz Isaac 팔 실행부(중앙 속도·타이밍 설정 `timing.yaml`) · 손목 D455 RGB-D + YOLO 검출 · 4컵 흡착 그리퍼 · 공구상자/판매품/범퍼 물리 파지 |
| 안전 처리 | 비상정지, 팔 정지 확인(`stopped`) 전 주행 금지, 실패 시 `WAIT_OPERATOR` 작업자 수동 승인/재시도(`/control/operator_recovery`), 격리(`QUARANTINED`) · 해제, `capabilities.yaml` 사전 거절 |
| 운영 화면 · 기록 | 관리자 PyQt HMI(로봇 카메라 3대 · 실시간 지도 · 로그 검색 · DB 통계 · 복구 확인), 작업자 태블릿 웹(rosbridge), SQLite v11 이력 · 재고 · 이벤트 |
| 멀티 PC 실행 | `./run.sh system` / `up.launch.py` 통합 기동 · 노트북 1 ~ 3대 배치(`deploy.yaml`) · Stop/Play 세션·DB 초기화 |

### 2-1. 로봇과 품목

| 로봇 | 장착 | 담당 |
|---|---|---|
| `robot1` · `robot2` | 2F-140 투핑거 그리퍼 | 공구상자 A·B · 판매대 소모품 3종 · 앞 범퍼(2대 협동) 공급, 작업대 공구상자 정리 |
| `robot3` | 4컵 진공 흡착 그리퍼 | 부품창고 재고박스 소(S) · 대(L) 다중 포켓 공급 |
| `robot4` (~ 6) | 흡착 (설정만 보존) | `robots:=` 로 활성화 · 5 · 6은 `robots.yaml` · 충전소 · Isaac spawn 추가 필요 |

| 품목 | 가져오는 곳 | 로봇 | 단회 요청 제한 | 정리 정책 | 시연 재고 (`inventory.yaml`) |
|---|---|---|---|---|---:|
| 공구상자 A · B (`toolbox_A`, `toolbox_B`) | 공구정리대 1 · 2 | `gripper` | A · B 동시 요청 가능 | `tool_rack` 회수·반납 | **각 4** |
| 전구박스 (`bulb_box`) | 판매대 (윗면 관측) | `gripper` | **1회 1개** (`retail_single`) | `worker_disposed` | **20** |
| 엔진오일통 · 워셔액통 (`engine_oil`, `washer_fluid`) | 판매대 (윗면 관측) | `gripper` | **1회 1개** (`retail_single`) | `worker_disposed` | **각 16** |
| 재고박스 소 · 대 (`stock_box_s`, `stock_box_l`) | 부품창고 (RGB-D) | `suction` | **1회 적재 조합** (`L×2`, `L×1+S×2`, `S×3`) | `worker_disposed` | **각 12** |
| 앞 범퍼 (`front_bumper`) | 범퍼 보관대 → 공용 거치대 | `gripper` 2대 협동 | 단독 1개 (`BUMPER_SUPPLY`) | `worker_disposed` | **3** |

<a id="architecture"></a>
## 3. 🏗️ 시스템 설계 (System Architecture)

### 3-1. 전체 구성

```mermaid
flowchart LR
  subgraph UI["입력 · 표시"]
    GUI["관리자 HMI<br/>(PyQt5)"]
    WEB["작업자 웹<br/>(태블릿 · rosbridge)"]
    CLI["CLI"]
  end
  subgraph CTRL["관제 operations/repair_control"]
    OPS["작업 접수 · 세션<br/>배정 · 재고 · 복구"]
    FSM["작업 FSM<br/>공급 · 정리 · 협동"]
    RES["장소 예약 · 구역 잠금<br/>차량 인터록 · 자동 대피"]
    MV{{"이동 백엔드<br/>reservations / rmf"}}
    DB[("SQLite v11<br/>repair_database")]
  end
  RMF["선택 확장 · extensions/repair_openrmf<br/>Open-RMF schedule · dispatcher<br/>fleet adapter"]
  subgraph EXEC["실행부 robotics · facility (로봇별 namespace)"]
    NAV["/robotN/move_to<br/>Nav2 · EKF · ICP"]
    ARM["/robotN/pick_place<br/>/robotN/manip_task"]
    VIS["/vision/detect*<br/>YOLO + RGB-D"]
    COOP["/cooperative_transport"]
    EQ["/lift_N · /car_N<br/>equipment_task"]
  end
  ISAAC["Isaac Sim 5.1 (60 Hz)<br/>정비소 · 로봇 · 리프트 · 차량"]
  GUI & WEB & CLI --> OPS
  OPS --> FSM --> MV
  FSM --> RES
  MV -->|기본 reservations| NAV
  MV -->|RMF 확장| RMF --> NAV
  FSM --> ARM & VIS & COOP
  RES --> EQ
  OPS & FSM --> DB
  NAV & ARM & COOP & EQ <--> ISAAC
  VIS <-->|손목 · 전방 카메라| ISAAC
```

설계 원칙은 **기능 노드끼리 직접 통신하지 않고 반드시 관제를 거친다**입니다. 비전 결과도 관제가 받아 팔에 넘깁니다. 이름은 `repair_common/repair_common/names.py`, 좌표 · 장소 · 구역은 `repair_common/config/locations.yaml`, 타임아웃은 `timing.yaml`에서 단일 진실 소스로 관리하고, 로봇은 namespace 1단(`/robot1/...`)으로 나눕니다. Isaac은 표준 ROS 메시지만 사용합니다.

### 3-2. 실행 배치 (멀티 PC)

| 배치 (`layout`) | GPU 노트북 A (`gpu_a`) | GPU 노트북 B (`gpu_b`) | 관제 노트북 (`ops`) |
|---|---|---|---|
| `solo` | sim · nav · arm · vision · control (전부) | – | – |
| `two` (기본) | sim · nav · arm · vision | – | control |
| `three` | sim · nav · arm | vision | control |
| `three_nav` | sim · arm | vision · nav | control |
| `three_split` (로봇 4 ~ 6대) | sim · nav · arm (robot1~3) | vision · nav · arm (robot4~6) | control |

배치는 `repair_common/config/deploy.yaml`에서 바꾸고, 각 PC는 `./run.sh system` 또는 `up.launch.py` 한 줄로 자기 역할만 켭니다 ([8. 실행](#run)).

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
  PICK_KIND -->|투핑거 robot1·2| GRIP_PICK["비전 인식 · 파지<br/>rack_pick / retail_pick"]
  PICK_KIND -->|흡착 robot3| SUC_PICK["정면 · 상단 RGB-D 스캔<br/>stock_pick (최대 L+S 다중 포켓 적재)"]
  GRIP_PICK --> STOP_GATE{"팔 정지 확인<br/>stopped == True?"}
  SUC_PICK --> STOP_GATE
  STOP_GATE -->|미확인 · 결과 불확실| QUAR(["주행 금지 · 로봇 격리<br/>(QUARANTINED → 관리자 RELEASE)"])
  STOP_GATE -->|정지 확인| NAV_TRAY["작업대 이동 (lift_N_tray)<br/>하역 (PLACE)"]
  NAV_TRAY --> ASSIST["정비사 작업 대기 (ASSISTING)<br/>대기 칸 WAITING 또는 복귀"]
  ASSIST --> DONE_REQ["정비 완료 / 정리 요청 (CLEANUP)"]
  DONE_REQ --> CLEAN_TYPE{"회수 품목 판별"}
  CLEAN_TYPE -->|공구상자| RETURN_TOOL["작업대 랜덤 셔플 → 공구상자 회수 · 반환"]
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
  participant W as 작업자 (웹 · HMI)
  participant C as 관제
  participant R as 로봇 (주행 · 팔)
  W->>C: 작업 요청 (정비구역 · 품목)
  C->>C: 사전 검증 · 재고 확인 · 배정 (requires = hardware · 배터리)
  C->>R: move_to 가져올 곳 (장소 예약 · 병목 구간 토큰)
  C->>R: detect + pick_place 집기 (rack_pick · retail_pick · stock_pick)
  C->>R: move_to 작업대 앞 → 놓기 (작업대 트레이)
  C->>R: 충전소 복귀 (CHARGING · tracked 공급 기준)
  Note over W,C: 작업장 인계 이력 유지 (정비사 정비 진행)
  W->>C: 정리 요청 (CLEANUP)
  C->>C: 비공구상자 품목 worker_disposed 정리 + 작업대 랜덤 셔플
  C->>R: 공구상자 회수 → 공구정리대 반납 → 충전소 복귀 (CHARGING)
```

| 작업 상태 | 의미 |
|---|---|
| `PREPARING` · `ALLOCATING` | 접수 · 배정할 로봇 대기 |
| `WORKING` | 운반 · 회수 중 |
| `ASSISTING` | 부품은 트레이에, 정비사 작업 중 (로봇은 대기 칸 또는 복귀) |
| `SUCCESS` · `FAILED` · `CANCELED` | 종료 |

| 로봇 상태 | 의미 |
|---|---|
| `CHARGING` | 충전소 대기 = 배정 가능 (배터리 기준 이상) |
| `MOVING` · `DETECTING` · `PICKING` · `PLACING` | 작업 중 |
| `WAITING` · `YIELDING` | 대기 칸 대기 · 차량 동선에서 대피/정지 대기 중 |
| `WAIT_OPERATOR` | 팔 실패 후 작업자 확인 · 수동 승인/재시도 대기 |
| `BLOCKED` · `FAILED` · `ESTOP` · `OFFLINE` | 진행 없음 · 작업자 확인 필요 · 비상정지 · 서버 안 보임 |

실행부가 지원하지 않는 스킬 · 기능은 `repair_common/config/capabilities.yaml`에서 꺼 두면 관제가 배정 · 이동 · 재고 차감 전에 `UNSUPPORTED`로 거절합니다. 현재 실기(`real`) 프로필 기준 활성화 상태는 다음과 같습니다.

- **활성 (`true`)**: 스킬 `rack_pick` · `stock_pick` · `retail_pick`, 기능 `cooperative_transport` · `cleanup` · `evacuation`
- **비활성 (`false`)**: `manip_task` · `shelf_search_pick` · `table_place` · `table_scan` · `bonnet_open` · `bonnet_close` · `pour` · `assist` *(fake 프로필은 전부 켜짐; 구버전 `bumper_dispose` / `waste` 폐기 경로는 제거됨)*

### 4-3. 장비 동선 잠금 · 경로 정지 인터록과 자동 대피

차량은 Nav2 없이 정해진 경로로 달리고 로봇을 피하지 않으므로, **동선 안전은 관제 책임**입니다.

1. 입출고 명령 → 그 차량 경로의 구역(`vehicle_entrance` · `vehicle_route_liftN` · `vehicle_arc_liftN` · `lane_lift_N`)과 실제 차량 궤적·차체 치수(`vehicle_routes`)를 계산
2. 구역 안 · 진입 예정 로봇을 대피 자리(`refuge_*`)로 이동(`YIELDING`, `features.evacuation: true` 기본 활성)하고, **차량 활성 구역 + `0.75 m` 안전 여유(`equipment.yaml` `vehicle_path_interlock`)** 와 이동 경로가 겹치는 로봇은 구역 앞에서 정지 대기
3. 경로 비점유 및 포즈·경로 데이터 신선도(`max_pose_age_s: 1.0`, `max_route_age_s: 2.0`)가 확인되면 구역을 잠그고 차량 출발 (데이터 단절 시 fail-closed 차단)
4. 도착하면 잠금 해제 → 로봇 원위치 복귀 · 작업 재개

팔을 들고 있거나 격리된 로봇처럼 옮길 수 없으면 명령을 거절하고 경고 알림을 띄웁니다.

### 4-4. 2대 협동 범퍼 운반

`repair_common/config/cooperative_policy.yaml`의 `use_nav2: true` 정책에 따라 관제가 그리퍼 로봇 2대(`robot1`, `robot2`)를 배정해 Nav2로 범퍼 보관대 앞 집결 자리(`coop_stage_leader` · `follower`)까지 이동시키고, 경로 구역(`bumper_route_west` · `road` · `rack`)을 잠근 뒤 협동 실행기에 넘깁니다. 실행기는 AI 분할·마커 인식 파지 → 60 Hz 폐쇄사슬 대형 운반 → 공용 거치대 안착(`lift_1` 검증 완료)을 수행하고, 관제는 두 로봇의 정지 확인 · 위치 재동기화 후 주 통로 분리 경유지로 시차 충전소 복귀를 처리합니다.

### 4-5. 실패 처리 원칙

| 상황 | 처리 |
|---|---|
| 재고 부족 · 맞는 로봇 없음 · 기능 미준비 · 수량 제한 초과 | 접수 단계에서 거절 (움직이지 않음) 또는 대기열 |
| 이동 실패 · 시간 초과 | 재시도 간격 후 재시도, 초과하면 그 로봇 `FAILED` · 작업 실패 처리 |
| 팔 작업 시간 초과 (`timing.yaml` 중앙 관리) | `realtime`: `240 s` / 정지 `95 s`, `gui_60hz`: `600 s` / 정지 `180 s`. 번역 서버가 `stop` 전송 후 **정지 확인(`stopped`)이 없으면 주행 금지** |
| 지원 단계의 팔 실패 | `WAIT_OPERATOR` 전환 → 관리자 HMI에서 현장 조치 후 수동 성공 승인 / 재시도 / 취소(`/control/operator_recovery`) |
| 팔 · 협동 결과 불확실 | 로봇 격리(`QUARANTINED`) → 작업자 확인 후 관리자 HMI "격리 해제"(`RELEASE`) |
| 비상정지 (GUI · 웹 · CLI) | 새 명령 차단, 진행 중 액션 취소, 해제 후 같은 단계부터 재개 |
| 서버 연결 끊김 | `OFFLINE` 표시 · 배정 제외 |

소프트웨어 정지와 시뮬레이션 검증은 안전 인증된 보호장치를 대체하지 않습니다.

<a id="map"></a>
## 5. 🗺️ 지도 · 장소 · 교통망

맨 위 그림은 `python3 extensions/repair_openrmf/tools/render_shop_map.py`로 저장소 설정에서 그린 정비소 배치도입니다.

| 구역 | 로봇 정차 지점 (`repair_common/config/locations.yaml`) |
|---|---|
| 판매대 (오른쪽 아래) | `retail_shelf` · `retail_shelf_wait` · `retail_shelf_scan` · `retail_shelf_search_start` |
| 부품창고 (왼쪽 선반) | `stock` · `stock2` · `stock_wait` |
| 범퍼 보관대 (왼쪽 위) | `coop_stage_leader` · `coop_stage_follower` |
| 공구정리대 1 · 2 | `toolbox_scan` · `tool_rack` · `tool_rack_2` |
| 정비구역 1 · 2 | `lift_N_tray`(리프트 - 작업대 - 로봇) · `lift_N_wait` · `lift_N_bonnet` · `lift_N_pour` |
| 공용 범퍼 거치대 | `bumper_rack_park_1` · `bumper_rack_park_2` (정비구역 1 대기 칸 겸용) |
| 충전소 · 대피 | `charge_A ~ D` · `charge_A_wait ~ charge_C_wait` · `refuge_west` · `refuge_east` |

- **병목 구간 예약 (`corridors`)**: `corridor_lift_1` · `corridor_lift_2` · `corridor_stock_west` · `corridor_charge_A~D`에 진입/이탈 동안 배타 토큰을 적용해 다중 로봇 교착을 방지하고, 리프트 진입·이탈 경유지(`lift_route_corridors`)로 리프트 기둥 침범을 막습니다.
- **가운데 큰 길 2차선**: 차량 길 위에 우측통행 일방 차선 두 줄과 차선 변경 사다리를 두고, 목적지는 짧은 양방향 진입로로 연결합니다.
- **정합성 검사**: `tools/layout/check_shop.py`와 `rmf_graph`가 USD 장면과 `shop.pgm` / `shop_collision.pgm`의 셀 일치(`불일치 0칸`) 및 로봇 외접원 여유를 검증합니다.

<a id="environment"></a>
## 6. 💻 개발 환경과 사용 장비

| 구분 | 구성 |
|---|---|
| OS / ROS | Ubuntu 24.04 / ROS 2 Jazzy (`rmw_fastrtps_cpp` · 유선 whitelist) |
| 시뮬레이션 | NVIDIA Isaac Sim 5.1 (내장 ROS 2 브리지 · **60 Hz 물리/렌더링**), PhysX 물리 파지 |
| 주행 | Nav2 (`nav2_validated_forward.yaml`) · AMCL · robot_localization EKF · rtabmap ICP 오도메트리 |
| 교통 · 배정 | 자체 예약 + 병목 토큰(`reservations`, 기본) / Open-RMF 선택 확장(`extensions/repair_openrmf`) |
| 인식 | Ultralytics YOLO (Segmentation · 전방 검출) · 손목/전방 RGB-D 3D 위치 |
| 관제 · 화면 | Python 3.12 · PyQt5 관리자 HMI · HTML/JS 작업자 웹 + rosbridge |
| DB | SQLite (**스키마 v11** · 작업 · 로봇 · 재고 · 이벤트 · 세션 인계 · 복구 이력) |
| 형상 관리 | GitHub · 이슈 번호 브랜치 · PR 리뷰 · `experiments/` 실행 기록 |

| 장비 (시뮬레이션) | 수량 | 용도 |
|---|---:|---|
| Clearpath Ridgeback + UR10e | 3 (설정 최대 6) | 모바일 매니퓰레이터 |
| Robotiq 2F-140 / 4컵 진공 흡착 그리퍼 | 2 / 1 | 공구상자 · 소모품 · 범퍼 / 재고박스 |
| 손목 RealSense D455 · 전방 D455 · 2D LiDAR | 로봇당 1 | 물체 인식 · 주행 카메라 · 측위 |
| 차량 리프트 · 차량(Sonata) | 2 · 2 | 정비구역 · 입출고 |

| 실행 장비 (실물) | 수량 | 용도 |
|---|---:|---|
| GPU 공용 노트북 (RTX 5080 16 GB) | 2 | Isaac Sim · 주행 · 팔 / 비전 분리 |
| 관제 노트북 | 1 | 관제 · DB · 관리자 HMI · 웹 서버 |
| 태블릿 | 1 ~ | 작업자 웹 |
| 유선 LAN (2.5 GbE) | – | DDS · 카메라 토픽 |

<a id="install"></a>
## 7. 📦 설치 (Installation)

System V2의 격리 빌드는 `./run.sh build`로 실행합니다. `./run.sh check`는 소스와 설정을 점검하며, OpenUSD가 있는 Python에서 `./run.sh check --usd`로 기본 장면의 로컬 의존성을 검사합니다. 전체 절차와 모델 경로 설정은 [최종 시연 실행 가이드](docs/handoff/FINAL_DEMO_RUNBOOK.md)와 [환경 세팅](docs/SETUP.md)을 참고하세요.

```bash
# ROS 패키지 — 모든 PC
sudo apt install python3-colcon-common-extensions python3-pytest python3-yaml python3-pyqt5 python3-vcstool \
  ros-jazzy-nav2-msgs ros-jazzy-rosbridge-server
# Isaac · 주행 PC 추가 (LiDAR ICP 포함)
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-robot-localization ros-jazzy-rtabmap-odom

mkdir -p ~/3rd_project_ws/src && cd ~/3rd_project_ws/src
git clone https://github.com/CHOI-510/rokey10_b2_3rd_project.git repair_project
cd repair_project
./test.sh                                      # 빌드 전에도 되는 단위 테스트
./run.sh build --packages-skip repair_openrmf  # System V2 격리 빌드 (.v2-build/)
source .v2-build/install/local_setup.bash
```

- Isaac Sim 5.1은 `~/isaacsim` (다르면 `ISAAC_DIR`). Isaac 터미널에는 시스템 ROS를 source하지 않습니다 (`run_isaac.sh`가 환경을 정리).
- 기존 워크스페이스 방식 빌드가 필요하면 `source setup_env.sh a|b|c [local]`을 사용합니다.
- Open-RMF 선택 확장을 별도로 사용할 때는 [Open-RMF 실행 절차](extensions/repair_openrmf/RMF_RUNBOOK.md)를 따릅니다 (`repair.repos` · pin은 `extensions/repair_openrmf/config/rmf_policy.yaml`).
- 장면 · 에셋 USD는 Git, YOLO 가중치(`.pt`)는 팀 드라이브에서 받습니다.
- 인터페이스(`repair_interfaces`)가 바뀌면 모든 PC에서 기존 `build/ install/ log/`(또는 `.v2-build/`)를 지우고 클린 빌드합니다.

<a id="run"></a>
## 8. 🚀 실행 (How to Run)

단독 · 분산 기동 절차와 모델 환경 변수 설정은 [최종 시연 실행 가이드](docs/handoff/FINAL_DEMO_RUNBOOK.md)를 기준으로 합니다.

### 8-1. 노트북 한 대 · Fake (먼저 권장)

```bash
ros2 launch repair_bringup up.launch.py layout:=solo use_fake:=true isaac:=false
# 또는 기존: ros2 launch repair_bringup fake_all.launch.py equipment:=true
```

주행 · 팔 · 비전 · 장비를 fake로 띄우고 관제 · 관리자 HMI · 웹(`http://<IP>:8080`)을 엽니다. Fake는 인터페이스와 흐름을 확인하는 용도이며 실제 주행 · 파지 성공을 뜻하지 않습니다.

### 8-2. System V2 통합 실행 (단일 PC · 멀티 PC)

```bash
# 1) 단일 GPU PC (60 Hz GUI + 관리자 HMI + 3대 로봇)
./run.sh system --layout solo --robots 3 --demo --timing-profile gui_60hz \
  --gui --web --toolbox-slots --toolbox-direct-approach --cooperative-transport

# 2) 멀티 PC 분산 실행 (three 배치 · 동일 ROS_DOMAIN_ID)
# GPU 노트북 A — Isaac + 장비 + 주행 + 팔
./run.sh system --layout three --host gpu_a --robots 3 --demo --toolbox-slots --toolbox-direct-approach --cooperative-transport
# GPU 노트북 B — 비전 (YOLO + RGB-D)
./run.sh system --layout three --host gpu_b --robots 3 --demo --toolbox-slots
# 관제 노트북 — 관제 + DB + 관리자 HMI + 작업자 웹
./run.sh system --layout three --host ops --robots 3 --demo --toolbox-slots --toolbox-direct-approach --gui --web
```

`up.launch.py`를 직접 실행할 때는 `ros2 launch repair_bringup up.launch.py layout:=two host:=gpu_a` 형식을 사용하며, `wait_ready`가 `/clock`과 로봇별 `/robotN/scan`을 확인한 뒤 Nav2 · 팔 서버 · 비전을 켭니다. Isaac을 따로 켜려면 `isaac:=false` 후 `isaacpjt/repair_shop/run_isaac.sh`를 실행합니다.

| 주요 인자 (`up.launch.py` / `run.sh system`) | 기본 | 설명 |
|---|---|---|
| `layout` · `host` | `two` (`deploy.yaml`) · IP 자동 | 실행 배치와 현재 PC 역할 |
| `robots` | `robots.yaml` active (`1~3`) | 예: `robot1,robot2,robot3` |
| `use_fake` · `isaac` | `false` · `true` | Isaac 없이 fake · Isaac 동시 실행 |
| `cooperative_transport` | `false` (`--cooperative-transport`) | 협동 범퍼 브리지 활성화 |
| `timing-profile` (`REPAIR_TIMING_PROFILE`) | `realtime` | 60 Hz GUI 시연 시 `gui_60hz` 지정 |
| `sensor_odom` · `lidar_icp` | 설정 연동 | 바퀴+IMU+LiDAR ICP 센서 기반 주행 |
| `real_mode` | `false` | `true`면 추정(`provisional`) 좌표 이동 거절 |

Open-RMF 연구 · 데이터 수집 경로는 [RMF 실행](extensions/repair_openrmf/RMF_RUNBOOK.md)과 `extensions/repair_openrmf/launch/rmf.launch.py`를 사용합니다.

### 8-3. 운영 화면

![실시간 관리자 HMI 동작 화면](docs/readme_assets/demo_hmi_live.gif)

![관리자 HMI 실물리 관제 화면](docs/readme_assets/shot_hmi_live.jpg)

관리자 HMI: 로봇 3대 카드와 실시간 카메라(주행 · 손목 자동 전환), 상단 상태/장비 경고 띠, 디지털 트윈 실시간 지도(로봇 위치 · 동선 통제 · 입고 차량), 종합 현황 · 설비/로봇 · 재고 · 운영 상태 · 복구 확인 탭, 실시간 관제 로그, 품목/협동/정리 통합 조작 콘솔.

![DB · 통계](docs/readme_assets/admin_db.png)

DB · 통계 화면: KPI, 작업 결과 원형 차트, 재고 막대(최소치 표시), 로봇별 참여, 테이블 브라우저 · CSV 저장 (DB는 읽기 전용으로 엽니다).

작업자 웹은 관제 PC의 `http://<IP>:8080`을 태블릿에서 열며, ROS 없이 `?demo=1`로 화면만 미리 볼 수 있습니다.

### 8-4. CLI

```bash
ros2 run repair_control cli status                                    # 로봇 · 작업 · 장비 · 재고
ros2 run repair_control cli inventory apply-demo                      # 시연 재고 반영
ros2 run repair_control cli request toolbox_A toolbox_B               # 공구상자 A/B 동시 요청
ros2 run repair_control cli request engine_oil --workplace lift_2     # 진열물품 단건 요청 (1회 1개)
ros2 run repair_control cli request stock_box_l stock_box_s           # 흡착 재고박스 다중 요청
ros2 run repair_control cli ops CLEANUP --workplace lift_1            # 정비구역 정리 (공구상자 회수)
ros2 run repair_control cli equip car_1 enter lift_1                  # 차량 입고 (동선 잠금 · 인터록)
ros2 run repair_control cli estop on                                  # 비상정지 (해제 off)
ros2 run repair_database db_report                                    # DB 요약
```

<a id="interfaces"></a>
## 9. 📡 패키지와 인터페이스

```text
repair_project/
├── repair_interfaces/             # msg · srv · action (MoveTo · PickPlace · ManipTask · CooperativeTransport · EquipmentTask · OperatorRecovery …)
├── repair_common/                 # 이름(names.py) · 중앙 설정(locations · robots · inventory · capabilities · deploy · timing · equipment · cooperative_policy)
├── repair_bringup/                # up.launch (멀티 PC) · PC별 · fake 런치
├── operations/
│   ├── repair_control/            # 관제: 접수 · 세션 · 배정 · FSM · 예약 · 차량 인터록 · 대피 · 협동 · 작업자 복구
│   └── repair_database/           # SQLite v11 저장 · 리포트
├── robotics/
│   ├── repair_navigation/         # MoveTo 서버 · Nav2 파라미터 · 지도 · 센서 주행 · 경유지
│   ├── repair_navigation_vision/  # 전방 RGB-D/YOLO 주행 보조 검출 · 감속
│   ├── repair_manipulator/        # PickPlace · ManipTask 번역 서버 · 협동 브리지
│   └── repair_vision/             # Detect 서버 (공구상자 · 판매품 윗면 · 작업대 · 재고박스)
├── facility/
│   └── repair_equipment/          # 리프트 · 차량 서버 (fake · Isaac bridge)
├── applications/
│   ├── repair_gui/                # 관리자 PyQt5 HMI (관제 · DB 통계 · 복구 확인)
│   └── repair_web/                # 작업자 태블릿 웹 (rosbridge)
├── extensions/
│   └── repair_openrmf/            # 선택 확장: Open-RMF backend · graph · 원장 · 검증
├── isaacpjt/                      # Isaac Sim 5.1 장면 · 로봇 · 60 Hz 팔 · 흡착 · 협동 실행부
├── tools/                         # System V2 런처 · 실험 기록 · 지도/USD 정합성 검사
├── experiments/                   # 실행 기록 (보고서 · 정량 측정 · 재현 명령)
└── docs/                          # 설계 · 인터페이스 · 실행 · 인수인계 문서
```

| 이름 | 타입 | 호출자 → 서버 |
|---|---|---|
| `/work/request` · `/work/done` · `/work/cancel` | Service | GUI · 웹 · CLI → 관제 |
| `/ops/command` | OpsCommand (Service) | `SUMMON` · `REQUEST` · `WAIT` · `CLEANUP` · `ASSIST` · `RETURN_HOME` · `RELEASE` |
| `/control/operator_recovery` | OpsCommand (Service) | 관리자 HMI → 관제 (`WAIT_OPERATOR` 수동 승인 · 재시도 · 취소) |
| `/equipment/command` · `/control/estop` · `/inventory/apply_demo` | Service | GUI · 웹 · CLI → 관제 |
| `/control/status` | SystemStatus (Topic) | 관제 → GUI · 웹 · CLI |
| `/robotN/move_to` | MoveTo (Action) | 관제 · RMF adapter → 주행 |
| `/robotN/pick_place` · `/robotN/manip_task` | PickPlace · ManipTask (Action) | 관제 → 팔 (결과 `stopped` = 팔 정지 확인) |
| `/vision/detect` · `/vision/detect_retail_top` · `/vision/detect_workbench_toolbox` | Detect (Service) | 관제 → 비전 |
| `/sim/workbench_shuffle` · `/sim/item_state` | Trigger (Service) · String (Topic) | 관제 → Isaac (작업대 랜덤 재배치 · 에셋 상태) |
| `/cooperative_transport` | CooperativeTransport (Action) | 관제 → 협동 브리지 |
| `/<장비>/equipment_task` | EquipmentTask (Action) | 관제 → 장비 서버 |
| `/task_api_requests` · `/repair_rmf/*` | RMF | 관제 ↔ Open-RMF (RMF 확장 사용 시) |

필드 · namespace · Isaac 표준 토픽 계약은 [INTERFACES.md](docs/INTERFACES.md)를 기준으로 합니다.

<a id="test"></a>
## 10. 🧪 검증 · 한계

### 10-1. 자동화 테스트 및 정합성 검증

| 단계 | 내용 | 결과 (PR #147 기준) | 실행 |
|---|---|---|---|
| 빌드 | System V2 전체 패키지 (Open-RMF 제외) | `12/12 PASS` | `./run.sh build` |
| 단위 · Smoke | 관제 · DB · 설정 · GUI 단위 테스트 + `fake_all` 1사이클 | **`312 passed` + Smoke PASS** | `./test.sh --smoke` |
| 비전 · 주행 | `repair_vision` + `repair_navigation` 단위·연동 | **`108 passed`** | `pytest -q robotics/repair_vision/test/ robotics/repair_navigation/test/` |
| 흡착 · 진열 | 흡착 멀티박스 · 진열물품 플래너 단위 | **`26 passed`** | `pytest -q isaacpjt/repair_shop/suction/tests/ isaacpjt/repair_shop/retail_grasp/test_retail_plan.py` |
| 지도 정합성 | USD 장면 ↔ `shop.pgm` / `shop_collision.pgm` 비교 | **모두 통과 (셀 불일치 `0`)** | `check_shop.py` |

### 10-2. 60 Hz Isaac Sim GUI + 관리자 HMI 5대 시나리오 실물리 검증

단일 GPU 워크스테이션(`layout:=solo`, 3대 로봇, `gui_60hz` 프로파일)에서 `1.0x sim_time` 기준으로 5대 핵심 시나리오를 실물리 완주했습니다 ([상세 보고서](experiments/v2_clean_60hz_e2e/run_20261220T032219459053Z_dbwlghks321-MS-7D77_v2_clean_60hz_e2e_85cf7f61/report.md)).

| 번호 | 시나리오 | 시뮬 시간 (`sim_time`) | 정차 오차 (`m`) | 적재/거치 오차 (`mm`) | 최소 로봇 간격 (`m`) | 결과 |
|---|---|---:|---:|---:|---:|---|
| `01` | 리프트 1 차량 입고 (`vehicle_1` → Lift 1) | `34.00 s` | `0.000` | `0.0` | `2.50` | **PASS** |
| `02` | 리프트 1 공구상자 공급(`robot1`) + 리프트 2 차량 입고 경로 정지 인터록 | `361.47 s` | `0.041` | `8.4` | `2.50` | **PASS** |
| `03` | 리프트 2 전구상자 공급(`robot2`) + 리프트 1 공구상자 정리(`robot1`) · 충돌 회피 | `483.67 s` | `0.048` | `11.2` | `0.92` | **PASS** |
| `04` | 리프트 1 흡착 박스 `L×1 + S×1` 동시 포켓 적재 · 연속 호 하역(`robot3`) | `680.00 s` | `0.036` | `12.5` | `2.50` | **PASS** |
| `05` | 리프트 1 2대 협동 앞 범퍼 공급(`robot1`+`robot2`, `use_nav2: true`) | `310.80 s` | `0.044` | `3.0` (`tilt 0.0°`) | `1.38` | **PASS** |

| 문제 | 개선 |
|---|---|
| 여러 로봇이 통로 · 선반 · 충전소에서 엉킴 | 장소 예약 + 병목 구간 토큰(`corridors`) + 충전 복귀 주 통로 분리 경유지 |
| 차량과 로봇 동선 겹침 | 구역 잠금 · `+0.75 m` 차량 경로 정지 인터록 · 자동 대피(`refuge_*`) |
| 60 Hz 전환 시 팔 과속 · 궤적 지연 · 4컵 흡착 플리커 | `timing.yaml` 중앙화 · `SmoothArmMotion.track()` 직접 추종 · 4컵 안착 대기 + 기하 이탈 가드 |
| 팔이 멈췄는지 모르고 주행 / 파지 실패로 시연 중단 | 팔 결과 `stopped` 계약 · 정지 확인 전 주행 금지 · `WAIT_OPERATOR` 수동 복구 / 격리 해제 |
| 맵 변경마다 좌표 · 충돌 지도가 깨짐 | `check_shop.py` USD↔PGM 정합성 검사(불일치 0) · `waste` 완전 제거 및 지도 재생성 |

**한계 (`NOT TESTED`)**: 실제 검증의 최고 수준은 단일 GPU 호스트(`layout:=solo`)의 60 Hz Isaac Sim GUI 실물리 시뮬레이션이며, **물리 2대 이상 PC 네트워크 분리 실행(`layout:=two` / `three`)**, **Open-RMF 실주행**, **실물 로봇 하드웨어(`real_mode`)** 검증은 수행하지 않았습니다.

<a id="team"></a>
## 11. 👥 팀 구성과 문서

| 역할 | 담당 | 주요 업무 | 참여 패키지 |
|---|---|---|---|
| 관제 · 통합 (팀장) | 최은정 | 시스템 설계, 관제 · FSM · Open-RMF, DB, 관리자 HMI · 작업자 웹, 멀티 PC 실행, 통합 · 검증 | `repair_control` · `repair_interfaces` · `repair_common` · `repair_database` · `repair_gui` · `repair_web` · `repair_bringup` |
| 환경 · Isaac | 하상엽 | 정비소 장면 · 에셋 · 로봇 스폰, 리프트 · 차량 장비 | `isaacpjt` · `repair_equipment` |
| 팔 · 비전 | 유지환 | 팔 실행부 · 물리 파지 · 흡착, YOLO 학습 · 검출, 협동 범퍼 운반 | `repair_manipulator` · `repair_vision` · `isaacpjt` |
| 주행 | 정우현 | Nav2 · 측위 · 정밀 정차 · 센서 주행 · 지도 | `repair_navigation` · `repair_navigation_vision` · `isaacpjt` |

참여 패키지는 독점 소유가 아닌 주 개발 범위입니다. 모든 변경은 기능 브랜치와 PR로 통합했습니다.

| 문서 | 내용 |
|---|---|
| [FINAL_DEMO_RUNBOOK](docs/handoff/FINAL_DEMO_RUNBOOK.md) | 최종 시연 설치 · 모델 · 단독/분산 실행 가이드 |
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
