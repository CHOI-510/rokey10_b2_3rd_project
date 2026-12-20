# System V2 통합 꼬임 원인 진단 및 최종 복구 · 재통합 설계 보고서 (최종 확정판)

- **작성 기준 시각:** 2026-12-19 02:30 KST (읽기 전용 분석 · 저장소 파일 수정/커밋/푸시/병합 없음)
- **조사 범위:** `origin/main` (`4b41b96`), 통합 PR **#142 · #144 · #145 · #146**, 원천 기능 PR **#134~#143** *(PR #123 제외)*
- **확정 설계 원칙:** 야매 시연용 임시 패치를 완전히 배제하고, **원래 V2 아키텍처 + 60 Hz 조작 검증 기준(#142) + 사용자 확정 지시사항 7대 원칙**(① 깨끗한 `#144+#146` 기준선 + `#145` 진짜 물리 수정 선별 이식, ② 차량 구역 앞 정지·대기 인터록, ③ 쓰레기 폐기 로직 및 쓰레기통 완전 제거 + 공구상자 전용 정리, ④ 진열 1개 · 흡착 `L×2`/`L×1+S×2`/`S×3` 완전 연동, ⑤ 60 Hz 속도·타임아웃 중앙화, ⑥ 3대 다중 로봇 충돌 방지/회피, ⑦ 협동 범퍼 운반 Nav2 `start_nav2` 적용)에 맞춰 재통합한다.

---

## 1. PR 계보 & "데스크톱 속도 수정"이 통합을 꼬이게 만든 연쇄 인과 분석

### 1.1 통합 브랜치 · PR 계보 타임라인

```mermaid
flowchart TD
    MAIN["origin/main (4b41b96)<br/>PR #133 병합 완료"] --> P142["PR #142 (af57cc1, 12/17 23:56)<br/>integration/60hz-unified-manipulation<br/>60 Hz 조작 Gate 0-4 PASS (5e99ced) + motion.yaml 중앙화"]

    MAIN --> P134["#134 주행·단건흡착"] --> P141["#141 다중주행·LiDAR"] --> P143["#143 충전소 경유지"]
    MAIN --> P137["#137 작업대 랜덤배치"]
    MAIN --> P139["#139 차량 유도선·인터록 (#135 포함)"]
    MAIN --> P140["#140 팔 실패 수동복구"]
    MAIN --> P136["#136 Stop/Play DB 초기화 (#138 포함)"]

    P142 --> P144["PR #144 (5ceb63f, 12/18 08:18, CHOI-510)<br/>integration/final-demo-verified<br/>5개 PR 병합 + 선언형 경유지/HMI + CPU 297 PASS<br/>(단, 60 Hz GUI 물리 주행 미완)"]
    P143 --> P144
    P137 --> P144
    P139 --> P144
    P140 --> P144
    P136 --> P144

    P144 --> P146["PR #146 (766230e, 12/18 14:02, CHOI-510)<br/>fix/timeline-reset-two<br/>2대 PC Timeline 초기화 (+33/-25, 3파일)"]

    P142 --> P145S5["PR #145 Stage 1~5 (eb30a37, 12/18 00:31)<br/>동일 5개 PR 독립 병합"]
    P143 --> P145S5
    P137 --> P145S5
    P139 --> P145S5
    P140 --> P145S5
    P136 --> P145S5

    P145S5 --> P145SPEED["PR #145 데스크톱 야간 10커밋 (f72837b~2dcd523)<br/>00:44~09:39 · 저RTF(0.16x)를 속도·주기 편법으로 덮으려다<br/>MPPI 4배 과부하 · Nav2 우회 · 좌표 변조 · 타임아웃 난립 발생"]
    P145SPEED --> P145CLASS["PR #145 교육장 급수정 (8ae941b, 12/18 18:58)<br/>integration/final-demo-60hz-e2e<br/>진짜 물리 수정 6건 + 녹화 지름길(--preplace/--park-vehicle) 혼재"]
```

- **병렬 분기 확인:** `#144`와 `#145`는 둘 다 정확히 **`af57cc1`(PR #142 HEAD)** 에서 갈라져 동일한 5개 원천 PR을 각자 병합했고 서로 합쳐지지 않았습니다.
- **코드 규모 비교 (`#142` 대비, 문서·실험 폴더 제외 순수 코드):**
  - `#142 → #144`: 102파일 (`+4,319 / -560`), CI·CPU 297테스트 전체 PASS.
  - `#144 → #146`: 3파일 (`+33 / -25`), 2대 PC Timeline Stop/Play 초기화 추가.
  - `#142 → #145`: 128파일 (`+8,015 / -702`), **`#144` 대비 84개 코드 파일(+4,119 / -565)** 이 추가로 분기·오염됨.

---

### 1.2 핵심 원인 규명: "로봇이 느리다" → 속도·주기 임의 수정의 5단계 연쇄 꼬임

Git 커밋(`e67ee27` → `6d997c8` → `9c21e7a` → `b472714` → `7ec08d0` → `8ae941b`)과 실험 기록(`experiments/final_demo_integration/{README,TRAINING_CENTER_20261218}.md`)을 대조한 결과, **실제 원인은 로봇 주행 속도가 아니라 단일 PC 60 Hz GUI 렌더링 CPU 병목(RTF `0.16~0.20x`)이었는데, 이를 속도·주기·타임아웃 편법으로 덮으려다 전체가 꼬인 것**으로 밝혀졌습니다.

| 단계 | 문제 커밋 (시각) | 임의로 바꾼 속도·주기·제어 설정 | 연쇄 충돌 및 장애 결과 |
|---|---|---|---|
| **근본 원인** | 데스크톱 단일 PC 실행 | 로봇 3대 × 메카넘 롤러 48개 + 매 스텝(60 Hz) GUI 렌더링으로 CPU 단일 스레드 포화 → **RTF `0.16~0.20x`** (시뮬 30초 ≈ 현실 160초) | 로봇이 느린 게 아니라 **시뮬레이션 시간 자체가 1/5배속**으로 흐름 |
| **꼬임 ①** | `e67ee27` (02:20) | `nav2_validated_forward.yaml` 임의 수정: `vx_min -0.25→-0.35`, `GoalAngleCritic threshold 0.4→1.8`, **`PathAngleCritic mode 0→2` (양방향)** | 정면 주행 선호가 무너져 비정상 회전·후진 발생 → `9c21e7a`에서 `mode: 0`만 되돌렸으나 `threshold 1.8` 오염 잔존 |
| **꼬임 ②** | `d04e95a` · `5ba2caa` · `762f545` · `140e804` · `6d997c8` (01:20~03:02) | 저RTF wall-clock 만료를 8개 파일 하드코딩 상향(`300→660s`, `270→600s`, `240→540s`, `300→1800s`, `180→360s`, `REPAIR_ARM_WALL_TIMEOUT`, `REPAIR_DETECT_TIMEOUT`), **`terminal_alignment` 정지 드리프트 5배 완화(`0.01→0.05m`, `1°→2.5°`)**, `sensor_freshness_sec` 5.7배 완화(`0.35→2.0s`), **`charge_return.xml` BT 재계획 주기 `5.0→0.5 Hz` 축소** | 정차 정밀도·센서 신선도 보호막 약화 + BT 재계획이 2초마다 1번으로 둔화돼 장애물·코너 대응 지연 |
| **꼬임 ③** | `b472714` (07:05) | "느리다(`0.081 m/s`)"며 **`nav2_omni_60hz.yaml` v1 신설**: `vx_max 0.8→0.85`, `vx_min -0.25→-0.55`, `vy_max 0.4→0.65`, **`PathAngleCritic`·`PreferForwardCritic` 전면 삭제** | 직후 Step 4(`run_20261218T072535Z`)에서 `refuge_west → (-5.80, -0.02) → toolbox_scan` **180° 헤어핀이 `prune_distance 2.5 m` 안에 겹쳐 영구 교착** |
| **꼬임 ④** | `7ec08d0` (07:37) | `nav2_omni_60hz.yaml` v2 과격 상향: **`vx_max→1.10`, `vx_min→-0.60`, `vy_max→0.70`, `ax_max 1.0→1.4`, `inflation_radius 1.0→0.80 m` 축소, `batch_size 1000→2000` & `iteration_count 1→2` (MPPI CPU 부하 4배 증가!)** + `move_to_server.py`에서 **`NavigateThroughPoses` 우회**(`_run_corridor_waypoint` `0.75 m` 강제 취소) | ① MPPI CPU 부하 4배 증가로 병목 역악화<br/>② `mp12`: 속도/`prune_distance` 영향으로 **충전소 정렬 실패** → 재원복<br/>③ `mp9`/`mp12`/`mp15`: 고속 + 좁아진 `inflation_radius` + 변조된 `locations.yaml`로 **LiDAR Stop 반복 잠김** → 2회 수동으로 Stop 끄고 탈출<br/>④ `mp17`: 리프트 2 경계 1 cm 침범<br/>⑤ 단일/다중 로봇 주행 엔진 이원화 |
| **진실 확인** | `8ae941b` (18:58) | `loop_profile.py` 계측 결과 **렌더 프레임 23 ms vs 물리 전용 6~7 ms** → `--render-every 2` + `physics_lidar._footprint_exits`만으로 속도 수정 없이 **RTF `0.16 → 0.46x` (3배)** 확보 | **속도 파라미터 상향은 완전히 잘못된 처방**이었음이 실측 입증됨. 그러나 꼬인 Nav2 프로필·우회·타임아웃·지름길 패치가 그대로 브랜치에 잔존 |

---

## 2. 원래 V2 구조 대비 잘못된 점(야매 패치) 전수 목록

| 분류 | 오염 파일 · 심볼 · 커밋 | V2 아키텍처 위반 내용 |
|---|---|---|
| **① 단일 진실 소스 붕괴** | `charge_return.py` (`_upper_pocket`, `_in_entry_lane`, `WEST_CORRIDOR_X`, `TOOL_RACK_BACKOUT_M`), `retail_supply.py` (`RETAIL_STANDOFF_M`, 경계 `10.0..14.5`), `ops_view.py` & `app.js` (`MULTI_PICK_ITEMS`, `TOOLBOX_CLEANUP_REASON` 이중 하드코딩) | `#144`가 `repair_common/config/locations.yaml`(`lift_route_corridors`, `request_group`)에 선언형으로 둔 규칙을 각 패키지 코드 내부에 중복 하드코딩 |
| **② 운영 경로에 녹화 지름길 침투** | `preplace.py`, `run_sim.py`(`--preplace`, `--park-vehicle`, `PREPLACE_STEP=30`), `equipment_link.py`(`park_if_started_on_lift`), `control_node.py`/`ops.py`/`pc_b.launch.py`/`up.launch.py`(`preloaded_handoffs`, `equipment_start`), `tools/demo/run_final_demo.py`(1,231줄 + 개인 경로 `/home/dbwlghks321/...` 5개 + 실측 XYZ 하드코딩) | 녹화 중간점프용 텔레포트·상태 위조 파라미터가 운영 관제 노드·런처·시뮬레이터 인터페이스에 직접 침투 |
| **③ 좌표 변조 → 땜질 악순환** | `locations.yaml`(`d0b332e`, `d04e95a`)의 `tool_rack`/`tool_rack_2`(`y=-5.60→-7.05`), `retail_shelf`(`-6.20→-7.35`), `bumper_rack_park_1/2`(`1.52→0.4`) → `charge_return.py` `tool_rack_backout()` (`8ae941b`) | 정차 좌표를 테이블 코앞으로 임의 전진시켜 LiDAR Stop 잠김을 유발한 뒤, 좌표 원복 대신 공구 테이블 전용 1.1 m 후진 경유점 땜질을 덧댐 |
| **④ 주행·관제 계약 우회** | `move_to_server.py` (`b472714`, `7ec08d0`), `retail_supply.py` (`d04e95a`), `control_node.py` vs `ops.py` (`e67ee27`) | `MoveToServer`가 `encounter`/`local_escape` 없을 때만 `NavigateThroughPoses` 우회(단일/다중 주행 엔진 이원화); `retail_supply`가 `ops.begin()` 우회해 이중 구역 잠금; `control_node._validate`와 `ops._request`의 품목 허용 규칙 불일치 |
| **⑤ 안전장치·게이트 약화** | `equipment.py` `EquipmentClient.send` (`5ba2caa`), `evacuation.py` (`e67ee27`, `8ae941b`), `status_monitor.py`, `terminal_alignment.py` (`d04e95a`), `arm_link.py` `_log_tray_pick` | `#139` 전송 전 취소 레이스 가드 삭제; `evacuation.movable()` 파지 보호 축소 및 `finish_move` 강제 종료; `status_monitor.py` 흡착 게이트 노출 누락; AMCL 정지 드리프트 5배 완화; 디버그 print 함수 잔존 |
| **⑥ 설정 분산·이름 충돌** | 타임아웃 8개 파일 산발 하드코딩 + 비공식 환경변수 2개, `nav2_omni_60hz.yaml` 분기, `arm_link.py`/`tray_insert.py` 물리 임계값 하드코딩, `config_loader.py`(`load_demo_inventory` vs `demo_inventory_config`) | 중앙 설정(`repair_common/config/`) 원칙 위배 및 `#144`/`#146`과의 API 충돌 |

---

## 3. 확정 지시사항을 모두 반영한 최종 복구 · 재통합 아키텍처 설계

### 3.1 복구 기준선 및 보존 vs 폐기 구분

- **확정 기준선:** 새 클린 통합 브랜치 **`integration/v2-clean-demo`** 를 **`PR #144 (5ceb63f)` + `PR #146 (766230e)`** 위에서 분기합니다.
  - `#144`는 `#142`(`af57cc1`, 60 Hz 조작 Gate 0~4 PASS) 위에 5개 원천 PR(`#143`=`#134+#141+#143`, `#137`, `#139`=`#135+#139`, `#140`, `#136`=`#138+#136`)을 V2 선언형 계약대로 병합하고 CI·CPU 297테스트를 모두 통과한 검증본이며, `#146`은 그 위에 2대 PC Timeline Stop/Play 초기화를 깔끔하게 올린 커밋입니다.
- **#145에서 선별 이식할 "진짜 60 Hz 물리·런타임 버그 수정" (9건):**
  1. `isaacpjt/repair_shop/worker_tray_scan.py`: Isaac 5.1 Replicator 렌더 프로덕트 파괴 금지(`_DEPTH_SOURCES` 재사용) — 다중 로봇 손목 카메라 무응답 버그 수정.
  2. `isaacpjt/repair_shop/coop_task_runner.py`: 폐쇄사슬 협동 운반 중 OmniGraph 바퀴 제어권 일시 분리/복구(`_suspend_graph_actuation`).
  3. `isaacpjt/repair_shop/toolbox_grasp/runtime.py`: `getattr(self.m, ...)` → `getattr(motion, ...)` `NameError` 수정.
  4. `isaacpjt/repair_shop/arm_link.py` + `tray_insert.py` + `arm_skills/tray.py`: `_goto2` 완료 수렴 보완, Pocket 실측 자세 재파지(`toolbox_regrasp_target`), 적재 시 검증된 고정각 닫기(`toolbox_close_command`) + 테이퍼 공구상자 `_slip_reflex` 제외 *(단, `_log_tray_pick` 제거, 상수는 `motion.yaml` 중앙화)*.
  5. `isaacpjt/repair_shop/equipment_link.py`: 60 Hz 차량 바퀴 정지마찰 해소(`_RollingMat mu=0.02`) + 도크 말단 감속/yaw 정렬.
  6. `isaacpjt/repair_shop/physics_lidar.py`: 볼록 footprint 사전 계산(`_footprint_exits`) CPU 경량화.
  7. `repair_common/repair_common/toolbox_slots.py` + `detect_server.py`: 비예약 정면 공구상자 검출 시 `default_slot` 영역 제한(옆 정리대 오검출 방지).
  8. `operations/repair_control/repair_control/vehicle_interlock.py` + `toolbox_pose.py`: sim-time 기준일 때 wall-clock 수신 만료(`max_pose_wall_s`) 분리 + 멀티 PC `wait_for_pose` 5초 대기.
  9. `isaacpjt/simulation/core/simulation_loop.py` + `nav_camera.py` + `loop_profile.py`: 기본값 `render_every=1`을 유지하는 선택적 `--render-every` 및 `REPAIR_SIM_PROFILE` 계측 도구.
- **완전 폐기할 `#145` 야매 패치:** 녹화용 지름길 일체(`preplace.py`, `--preplace`, `--park-vehicle`, `preloaded_handoffs`, `equipment_start`, `park_if_started_on_lift`), `tools/demo/run_final_demo.py`(1,231줄) 및 `run.sh final-demo`, `locations.yaml` 좌표 변조 및 `tool_rack_backout()`, `nav2_omni_60hz.yaml`, `move_to_server.py` `NavigateThroughPoses` 우회 분기, HMI 품목·문자열 이중 하드코딩, `retail_supply.py` `ops.begin()` 우회, 8개 파일 산발 타임아웃 하드코딩·환경변수, `terminal_alignment.py` 드리프트 5배 완화, `_log_tray_pick`.

---

### 3.2 차량 경로 점유 인터록 — "로봇 최종 경로에 차량 구역 겹침 시 그 앞에서 정지·대기"

```mermaid
flowchart LR
    REQ["로봇 이동 요청<br/>(현재 위치 → 경유지 → 최종 목적지)"] --> CHK{"최종 이동 경로가<br/>활성 차량 구역(+0.75 m)과<br/>겹치는가?"}
    CHK -- "아니오 (무관 구역)" --> GO["정상 이동 진행<br/>(차량 경로 비침범 보장)"]
    CHK -- "예 (겹침 발생)" --> STAGE["차량 구역 진입 직전<br/>안전 경계/대기점 산출<br/>(구역+0.75 m+로봇 반경 바깥)"]
    STAGE --> STOP["차량 구역 앞에서 정지·대기<br/>(RobotState.WAITING · stop_confirmed)"]
    STOP --> WAIT["차량 통과 및<br/>구역 잠금 해제 대기"]
    WAIT --> RESUME["최종 목적지로 자동 재개"]
```

- **구현 설계 (`operations/repair_control/repair_control/{vehicle_interlock,reservations,equipment,scenario_fsm}.py`):**
  1. **경로-차량 구역 교차 판정:** 활성 차량이 잠근 `equipment.yaml`의 `routes.vehicle[lift]` 구역 + `#139`의 실제 차량 `swept footprint + safety_margin_m (0.75 m)` 폴리곤에 대해, 로봇의 `(현재 위치 → 경유지 → 최종 목적지)` 경로 선분(+ 로봇 footprint 반경)이 교차하는지 검사.
  2. **비교차 로봇:** 차량과 무관한 구역(예: `lift_2` 작업 중 서쪽 `stock`↔`charge_A` 이동)은 전역 차단하지 않고 정상 주행.
  3. **교차 로봇 — 차량 구역 앞 정지·대기:**
     - **차량이 이미 운행 중일 때:** 로봇이 구역 밖이라면 경로상 차량 구역 진입 직전 안전 지점(구역 바깥 `wait` 또는 경로-경계 교차점 직전 안전 포즈)까지 이동 후 `RobotState.WAITING` + `stop_confirmed`로 정지·대기 → 차량 도착 및 구역 잠금 해제 시 최종 목적지로 자동 이어서 이동.
     - **로봇이 이미 주행 중일 때 차량 출발 요청 시:**
       - 로봇이 이미 차량 구역 **내부**에 있으면 `#139` fail-closed 원칙대로 차량 출발 거부(충돌 원천 차단).
       - 로봇이 차량 구역 **외부**에서 접근 중이면 구역 진입 전 안전 지점에서 로봇의 `MoveTo`를 일시 중단(`WAITING` + `stop_confirmed`)시켜 세워 둔 뒤 차량 진행 → 차량 완료 후 `scenario_fsm` `_Retry()`로 로봇 이동 자동 재개.
  4. **안전 불변식 유지:** pose/route 만료 시 fail-closed, `EquipmentClient.send()` 전송 전 취소 가드 100% 보존, `Collision Monitor → Drive Gate` 비상 정지 유지.

---

### 3.3 정리(Cleanup) 로직 변경 및 쓰레기통(`waste`) 완전 제거

> **확정 스토리:** 리프트에서 정리(`CLEANUP`)를 요청하면 진열물품 3종 · L/S 박스는 **"작업자가 직접 버렸다"** 로 처리해 트레이와 세션 원장에서 즉시 정리하고, **공구상자(`toolbox_A/B`)만 작업자 트레이 내 랜덤 위치에 서 있는 상태로 남겨 로봇이 회수·선반 반납**한다. 쓰레기 버리기 로직과 리프트 2 옆 쓰레기통 일체를 완전히 제거한다.

1. **3D 장면(USD) · 지도에서 쓰레기통 제거:**
   - `isaacpjt/assets/environment/repair_shop/shop_design.usda` line 306 `def "WasteBinVisual"` 블록 전체 삭제.
   - `isaacpjt/assets/environment/repair_shop/environment_setting_robot1_nav_05.usd` 내 `/World/ScrapStorage` Prim 영구 제거.
   - `tools/layout/scene_map.py --write`로 `robotics/repair_navigation/maps/{shop,shop_collision}.pgm` 재생성 및 `tools/layout/check_shop.py` 불일치 `0`칸 확인.
2. **공통 설정 및 HMI 정리:**
   - `repair_common/config/locations.yaml`: `waste`, `waste_wait`, `waste_route`, `items.waste` 삭제; `part_A.return_item` 정리; 비공구상자 품목(`front_bumper`, `bulb_box`, `engine_oil`, `washer_fluid`, `stock_box_s`, `stock_box_l`)의 `cleanup_to: waste` 삭제 → `cleanup_policy: worker_disposed` 선언 (`toolbox_A`, `toolbox_B`만 `cleanup_to: tool_rack` 유지).
   - `repair_common/config/manipulation/skills.yaml`: `items.waste`, `place_targets.bin` 삭제.
   - `repair_common/config/capabilities.yaml`: `skills.drop`, `skills.cleanup_pick`, `features.bumper_dispose` 제거.
   - `repair_common/config/cooperative_policy.yaml`: `BUMPER_DISPOSE` 항목 삭제.
   - `applications/repair_gui/repair_gui/ops_view.py` & `applications/repair_web/web/app.js`: `범퍼 폐기` 버튼 삭제, `DEMO_CFG` 내 `waste`/`waste_wait` 삭제.
3. **관제 (`ops.py`) & 작업대 셔플 (`workbench_shuffle.py`) 재설계:**
   - `ops.py`에서 `waste` 폐기용 `CleanupRunner` 분기와 `BUMPER_DISPOSE` 경로 제거.
   - `ops._cleanup(workplace, robot_ids)`에서 세션 미정리 품목을 `toolboxes`(`cleanup_to == 'tool_rack'`)와 `worker_disposed`(진열 3종 · L/S 박스)로 분리:
     - `/sim/workbench_shuffle/{workplace}` 호출 → **`workbench_shuffle.py`** 가 해당 트레이 위 비공구상자 물품을 트레이에서 제거/비활성화(*작업자 직접 폐기*)하고, **오직 공구상자(`toolbox_A`, `toolbox_B`)만 트레이 내 충돌 없는 랜덤 XY·Yaw에 서 있는 자세(upright)로 재배치**.
     - 관제는 `worker_disposed` 항목을 원장·DB에 `worker_disposed`로 마감(재고 복원 없음)한 뒤, `toolboxes`가 있으면 **`ToolboxCleanupRunner`** 로 공구상자만 회수·선반 반납(`inventory +1`)·충전소 복귀; `toolboxes`가 없으면 로봇 출동 없이 `"소모품/박스 작업자 폐기 완료 (회수할 공구상자 없음)"`으로 완료.
   - HMI `정리` 버튼은 해당 리프트에 미정리 인계 품목(공구상자 단독, 소모품 단독, 혼합 모두 포함)이 1개 이상 있으면 활성화.

---

### 3.4 운반 수량 제한 및 흡착 다중 적재 조합 완전 연동 (권장안 1-A 확정)

- **진열물품 3종 (`engine_oil`, `washer_fluid`, `bulb_box`):**
  - `locations.yaml`에 `request_group: retail_single`, `max_total: 1` 선언 → HMI·관제 모두 **1회 1개 단독 요청**만 허용.
- **공구상자 2종 (`toolbox_A`, `toolbox_B`):**
  - `locations.yaml`에 `request_group: toolboxes` 선언 → 기존대로 **`toolbox_A` + `toolbox_B` 동시 선택 허용**(2대 배정, 각 1개).
- **흡착 로봇 (`robot3` — `stock_box_l`, `stock_box_s`):**
  - `repair_common/config/manipulation/skills.yaml`에 `suction_trip_capacity: [[L, L], [L, S, S], [S, S, S]]` 단일 선언(`multi_box_plan.CAPACITY`와 동일 진실 소스) → 허용 조합은 **`L×1`, `L×2`, `S×1`, `S×2`, `S×3`, `L×1+S×1`, `L×1+S×2`** 뿐이며 `len(plan_batches(L, S)) > 1`이면 즉시 차단.
  - **HMI (`worker_gui.py` & `app.js`):** `stock_box_l`(스피너 `0~2`) · `stock_box_s`(스피너 `0~3`) 수량 선택기 추가, 조합 상한 도달 시 추가 증가 자동 잠금.
  - **관제 → Isaac 다중 적재 브리지 완전 연결:**
    1. `skills.yaml`의 `suction_transfers.robot3`에 선반 후보 Prim 목록(`StockBox_1_1_1/0/2_L`, `StockBox_1_1_4/3/5_S`) 등록 + 60 Hz 작업대 컬럼 `[0.78, 1.06, 0.48]` 유지.
    2. `control_node.on_work_request()`에서 흡착 조합 요청(예: `L×1 + S×2`)을 **`robot3` 1대에 단일 Task로 배정**.
    3. `scenarios/stock_supply.py` + `arm_skills/suction_transfer.py`를 확장해 `robot3`가 요청된 조합 목록을 **선반 연속 픽업 + Pocket 컴팩션(`multi_box_plan.plan_compaction`) → 작업대 1회 주행 → 트레이 다중 슬롯 연속 하역(`plan_worker_tray_slots`) → 충전소 복귀**까지 1회 왕복으로 완주하도록 연결(이미 Gate 3에서 60 Hz 물리 검증된 `multi_box_plan`·`transfer_geometry` 재사용).

---

### 3.5 다중 로봇(`robot1`, `robot2`, `robot3`) 간 충돌 방지 / 회피 및 경로·구역 경합 해결 (신규 확정)

현재 `#144` 코드 점검 결과, **`encounter_yield`(교행 양보)가 `default=false`이고 `sensor_odom:=true`일 때 강제 에러로 막혀 있으며(`robot.launch.py:152`), `isolated_local_escape`도 `default=false`·`robot3` 미지원** 상태입니다. 즉 현재는 2대 이상이 공용 복도에서 마주치면 `Collision Monitor` Stop에 걸려 서로 교착되는 구조적 공백이 있습니다. 이를 아래 **4계층 통합 충돌 방지 아키텍처**로 해결합니다.

| 계층 | 담당 모듈 | 해결하는 충돌/경합 유형 | 구체 구현 사항 |
|---|---|---|---|
| **1계층: 관제 목적지·병목 구역 예약** | `operations/repair_control/reservations.py` + `locations.yaml` | 같은 작업대/선반/충전소 진입 경합, 좁은 진입로 정면 충돌 | ① 기존 목적지 1로봇 배타 예약 및 `*_wait` 대기점 유지<br/>② **공용 병목 구간(리프트 1/2 진입로 `lift_*_wait↔tray`, 서쪽 창고 통로, 충전소 진출입구 `charge_*_wait`)** 에 경합 예약(corridor token) 적용해 진입/이탈 동시 교착 원천 차단 |
| **2계층: 다중 로봇 복도 교행 양보** | `robotics/repair_navigation/encounter_coordinator.py`, `encounter_move.py`, `robot.launch.py`, `pc_a.launch.py` | 중앙 복도·교차로에서 2~3대 로봇이 마주치거나 교차할 때 정면 교착 | ① **`robot.launch.py:152`의 `sensor_odom + encounter_yield` 차단 해제 및 정합:** `odometry/filtered` + `amcl_pose` + `DriveGate` + `#143` `ChargeRoute`는 이미 `encounter_move.py`와 호환되므로 다중 로봇 실행(`robots >= 2`) 시 `encounter_coordinator`를 기본 활성화<br/>② **로봇별 실제 footprint 적용:** `encounter_coordinator`가 단일 footprint 대신 `robot1/2`는 기본 footprint(`x=+0.52 m`), `robot3`는 `robot3_safety.yaml`의 확장 footprint(`x=+0.67 m`)를 로드해 적재 상태에서도 안전한 측면 양보(`yielding`→`holding`→`passing`→`resume`) 수행<br/>③ **우선순위 규칙:** 적재/협동/복귀 우선순위로 양보 로봇 결정(교착 시 1대만 양보) |
| **3계층: 국소 장애물 탈출** | `robotics/repair_navigation/local_escape.py`, `params/multi_robot/*.yaml` | 정적 장애물·코너 스침으로 Stop 폴리곤에 걸린 단일 로봇 탈출 | ① `robot1`/`robot2`는 `isolated_local_escape` 활용하되, **2계층 `encounter_coordinator`가 활성 세션을 소유 중이면 교행 명령을 우선**해 공유 공간 이중 기동 충돌 방지<br/>② `robot3`는 확장 Stop 영역(`0.81 m`)을 유지하고, 팔/카메라 실측 바운드 검증 완료 시에만 `local_escape` 활성화(미검증 시 안전 정지 + 양보/재계획 우선) |
| **4계층: 실시간 센서 물리 방어** | `isaacpjt/repair_shop/physics_lidar.py`, Nav2 `Collision Monitor` → `DriveGate`, D455 비전 감속 | 예측 못한 동적 접근·근접 접촉 최종 방어 | `#141` 자기 차체/적재물 LiDAR 필터링 + `#145` `_footprint_exits` 경량화로 외부 로봇·사람·차량만 정밀 감지 → `Collision Monitor` Stop/Slowdown → `DriveGate` 단일 `cmd_vel` 최종 출력 보장 |

---

### 3.6 협동 범퍼 운반에 Nav2 적용 (`use_nav2: true` / `start_nav2` 하이브리드 아키텍처, 신규 확정)

기존 V2 코드(`cooperative_bridge_server.py` + `coop_task_runner.py`)에 이미 설계되어 있는 **`start_nav2` 3단계 하이브리드 구조**를 60 Hz 기준선에 맞춰 정식 활성화·완성합니다. *(주의: 강체 범퍼를 양팔로 함께 든 29 m 운반 본 구간을 독립된 2개의 Nav2 MPPI로 굴리면 상대 위치 오차 ±5~10 cm로 범퍼가 찢어지거나 파지가 풀리므로, **집결과 복귀는 Nav2 자율주행, 강체 결합 대형 운반 구간만 60 Hz 폐쇄사슬 대형 제어 + 관제 구역 잠금**으로 역할을 명확히 나눕니다.)*

```mermaid
flowchart LR
    S0["관제 ops._coop()<br/>협동 경로 구역 잠금<br/>+ 타 로봇 구역 앞 대기/대피"] --> S1["1단계: Nav2 집결 (PHASE_GATHERING)<br/>/robot1/move_to → coop_stage_leader<br/>/robot2/move_to → coop_stage_follower<br/>(리프트 비침범 경유지 + 다중로봇 교행 적용)"]
    S1 --> S2["2단계: 60 Hz 폐쇄사슬 결합·운반·안착<br/>(CoopTaskRunner start_nav2)<br/>OmniGraph 바퀴 일시 분리 → 최종 1.5m 정밀 도킹<br/>→ AI/ArUco 파지 → 대형 유지 운반 → 수령대 안착<br/>→ 복도 이탈 → OmniGraph 바퀴 복구"]
    S2 --> S3["3단계: Nav2 복귀 (PHASE_RETURNING)<br/>nav2_return 수신 → /robot1·2/move_to<br/>(#143 charge_A/B_wait 경유지 + 다중로봇 교행)<br/>→ 구역 잠금 해제"]
```

- **구체 통합 및 검증 포인트 (`cooperative_policy.yaml`, `cooperative_bridge_server.py`, `coop_task_runner.py`, `ops.py`):**
  1. **설정 전환 (`repair_common/config/cooperative_policy.yaml`):**
     - `cooperative.use_nav2: true`로 전환 (`CooperativeBridgeServer`가 자동으로 `start_nav2` 흐름 수행).
     - `lift_2` 협동 경로(`bumper_route_road_east`, `bumper_route_rack_2`) 포함 시 `check_shop.py` 클리어런스 검증 통과 유지.
  2. **1단계 Nav2 집결 충돌 방지 (`_drive_pair_nav2`):**
     - `robot1`(Leader, `charge_A`)과 `robot2`(Follower, `charge_B`)가 동시에 `coop_stage_leader (-8.49, 0.90)` / `coop_stage_follower (-6.01, 0.90)`로 Nav2 주행할 때 충전소 출구와 서쪽 통로에서 서로 부딪히지 않도록 **3.5절 다중 로봇 교행(`encounter_coordinator`) + 시차 출발(또는 `leader` 선진입 후 `follower` 진입)** 을 적용하고, 두 로봇 모두 `stop_confirmed` 확인 후 `start_nav2`로 핸드오프.
  3. **2단계 폐쇄사슬 전환 & 복구 안정화 (`coop_task_runner.py`):**
     - `start_nav2` 진입 직전 `_suspend_graph_actuation((lid, fid))`로 Nav2 OmniGraph `/robotN/cmd_vel=0` 간섭 차단 → 60 Hz 검증 완료된 측면 도킹·AI 분할·1-pass ArUco·양팔 동시 하강·대형 유지 운반·안착·복도 이탈 수행 → `_restore_graph_actuation()`으로 즉시 Nav2 바퀴 제어권 복구 후 `<cid> nav2_return` 발행.
  4. **3단계 Nav2 복귀 시 측위·DriveGate 정합 검증 (핵심 리스크 선제 대응):**
     - 2단계 폐쇄사슬 운반(약 29 m) 동안 메카넘을 직접 구동하므로, `<cid> nav2_return` 직후 **`DriveGate` 헬스/하트비트 재확인 + AMCL/EKF/TF 위치 오차(실제 포즈 vs AMCL) 정합 확인** 후 `/robot1/move_to`, `/robot2/move_to`로 `#143` 충전소 경유지(`charge_A_wait`, `charge_B_wait`) 복귀를 수행. (필요 시 `nav2_return` 전환 시점에 `DriveGate` 리셋/동기화 훅 보완.)
  5. **타 로봇(`robot3`) 및 차량과의 예약 구역 연동 (`ops.py` + `reservations.py`):**
     - `ops._coop()` 시작 시 협동 경로 구역(`route_zones`) 잠금 → 구역 내 타 로봇은 `refuge` 또는 본인 충전소로 대피(`#144` 계약), 구역 밖에서 접근하는 타 로봇(`robot3`)은 **3.2절과 동일하게 잠긴 협동 구역 앞에서 정지·대기** → 3단계 복귀 완료 후 구역 잠금 해제.

---

### 3.7 속도 · 타임아웃 · 60 Hz 설정 중앙화 설계

| 영역 | 정상화 후 단일 진실 소스 (`repair_common/config/`) |
|---|---|
| **시뮬레이션 주기** | `isaacpjt/repair_shop/sim_config.yaml` (`physics_hz: 60`, `rendering_hz: 60`). `--render-every`는 명시적 성능 옵션(기본 `1`). |
| **팔·그리퍼·흡착·협동 속도/허용치** | **`repair_common/config/manipulation/motion.yaml`** 단일 파일 (`arm_link.py` 닫기 파라미터·`tray_insert.py` 허용치도 흡수). |
| **Nav2 주행 속도·제어** | **`robotics/repair_navigation/params/nav2_validated_forward.yaml`** 단일 기준선(`nav2_omni_60hz.yaml` 폐기). `robot3` 확장 footprint/Stop은 `robot3_safety.yaml` 유지. |
| **타임아웃 · 센서 신선도** | **`repair_common/config/timing.yaml` (신규 중앙 설정)** 에서 `move_to`, `pick_place`, `coop`, `vehicle`, `pose_wait`, `vehicle_interlock_wall_s`, `sensor_freshness_s` 및 실행 프로파일(`realtime` / `gui_60hz`)을 일괄 관리. `terminal_alignment.py` AMCL 드리프트 5배 완화 원복(`0.01 m / 1.0°`). |

---

## 4. 단계별 재통합 실행 · 기존 PR 정리 · 검증 계획

### 4.1 단계별 구현 순서 (새 클린 브랜치 `integration/v2-clean-demo`)

| Stage | 구현 범위 | 완료 검증 Gate |
|---|---|---|
| **Stage 1** | `PR #144 (5ceb63f)`에서 **`integration/v2-clean-demo`** 분기 + `PR #146 (766230e)` 2대 PC Timeline 초기화 병합 | `./run.sh build` (12 pkgs), `./test.sh` 전체 PASS |
| **Stage 2** | `#145` 진짜 60 Hz 물리·비전 수정 9건 클린 이식 + 속도·타임아웃 중앙화(`motion.yaml`, `timing.yaml`, `nav2_validated_forward.yaml` 단일화) | `./test.sh` + ROS/Isaac pytest 전수 PASS, `git diff --check` |
| **Stage 3** | 쓰레기통(`ScrapStorage` / `WasteBinVisual`) 및 `waste` 설정·로직·웨이포인트 완전 제거 + 공구상자 전용 정리(`ops.py`, `workbench_shuffle.py`) + 지도 재생성 | `scene_map.py --write`, `check_shop.py` 불일치 `0`칸, 혼합 리프트 정리 단위/물리 PASS |
| **Stage 4** | 차량 경로 점유 인터록("최종 경로 겹침 시 차량 구역 앞 정지·대기 → 통과 후 재개") + 다중 로봇 4계층 충돌 방지(`encounter_coordinator` 센서 호환·로봇별 footprint·병목 예약) | 차량 인터록·다중 로봇 교행 단위 테스트 PASS + 2~3대 동시 주행 무충돌 실검증 |
| **Stage 5** | 운반 수량 제한(진열 1개 · 흡착 `L×2`/`L×1+S×2`/`S×3`) HMI + 관제 + `SuctionTransfer` 다중 적재 브리지 완전 연동 | HMI/관제 조합 테스트 PASS + `robot3` 다중 박스 60 Hz GUI 관제 E2E PASS (`arm_path_surveyed: true`) |
| **Stage 6** | 협동 범퍼 운반 Nav2(`use_nav2: true`, `start_nav2`: Nav2 집결 → 60 Hz 폐쇄사슬 운반 → Nav2 `#143` 충전소 복귀) 적용 및 측위/DriveGate 정합 검증 | 2대 협동 범퍼 Nav2 집결·운반·복귀 + 타 로봇 구역 앞 대기 60 Hz GUI E2E PASS |
| **Stage 7** | **전체 60 Hz GUI 관제 통합 E2E 실검증 (단독 + 2대 PC):** 차량 앞 정지·재개 → 공구상자 A+B → 진열 3종 단건 → 흡착 다중 조합 → 혼합 리프트 정리(소모품 작업자 폐기 + 공구상자 랜덤 셔플 회수) → 3대 동시 주행 충돌 회피 → 협동 범퍼 Nav2 → `#140` 수동 복구 → `#136+#146` Stop/Play 초기화 | 전 항목 HMI → 관제 FSM → Isaac 60 Hz GUI → DB/재고 반영 → 충전소 복귀 연속 통과 |

### 4.2 기존 PR 정리 방안
- **`integration/v2-clean-demo` → `main` 단일 공식 통합 PR 생성** (검증·CI 전체 통과 후 PM 승인 대기).
- 검증 완료 후 **`#142`(1차 위임), `#144`(구 통합), `#145`(시연 급수정 WIP), `#146`(2대 PC 초기화)** 는 새 공식 통합 PR로 대체되었음을 코멘트로 남기고 **Close** 처리. **`#123`** 은 계속 무시.

---

## 5. 집 데스크톱 GPU AI 위임 실행 가이드

### 5.1 가장 안전하고 깔끔한 위임 방식 (파일 전달 방법)
- **권장 방식 — 새 세션 시작 + 본 설계 보고서 파일을 직접 첨부(또는 복사)하여 전달:**
  - 현재 이 대화의 보고서 파일은 아직 Git에 커밋하지 말라고 하신 상태이므로, **최종 승인 후** 아래 두 가지 중 하나를 선택하시면 됩니다:
    1. **가장 깔끔한 방법 (추천):** 지금 승인해 주시면 데스크톱에서 **새 브랜치 `integration/v2-clean-demo`를 만들고 본 설계서를 `docs/handoff/V2_CLEAN_RECOVERY_SPEC.md`로 첫 커밋**해 둔 뒤, 데스크톱 GPU AI가 바로 그 문서를 읽고 Stage 1~7을 진행하게 합니다. *(이력 보존 + 세션이 끊겨도 재개 가능)*
    2. **Git 커밋 없이 바로 넘길 경우:** 본 보고서 파일(`v2_recovery_diagnosis_report.md`)을 복사해서 데스크톱 GPU AI 새 세션의 첫 프롬프트에 파일 첨부(또는 경로 지정)로 바로 넘겨주시면 됩니다.
- **새 세션 vs 기존 세션:**
  - 기존 데스크톱 세션은 어제 속도 수정·야매 패치(`#145`) 맥락이 컨텍스트에 오염되어 있으므로, **반드시 데스크톱에서 완전히 새 세션**을 열어 깔끔한 컨텍스트로 시작하는 것을 강력히 권장합니다.

### 5.2 데스크톱 GPU AI 실행 순서 (Stage별 체크포인트 운영)
1. **Stage 1~2 (기준선 구축 + 진짜 물리 수정 이식 + 중앙 설정화)** 완료 후 → `./run.sh build` + `./test.sh` 통과 보고 확인.
2. **Stage 3~4 (쓰레기통 제거 + 차량 앞 정지 인터록 + 3대 다중 로봇 충돌 회피)** 완료 후 → `check_shop.py` + 2~3대 동시 주행 & 차량 인터록 GUI 검증 확인.
3. **Stage 5~6 (수량 제한 + 흡착 다중 브리지 + 협동 범퍼 Nav2 `start_nav2`)** 완료 후 → 각 기능 60 Hz GUI 실검증 확인.
4. **Stage 7 (전 기능 연속 E2E + Stop/Play + PR 정리)** 완료 후 → 최종 보고 및 PR 오픈.

### 5.3 데스크톱 GPU AI용 복붙 실행 프롬프트 초안

```markdown
너는 지금부터 `CHOI-510/rokey10_b2_3rd_project` 저장소의 **System V2 최종 통합 복구 및 60 Hz GUI 실검증**을 맡는다.
첨부된 설계 보고서(`v2_recovery_diagnosis_report.md` 또는 `docs/handoff/V2_CLEAN_RECOVERY_SPEC.md`)를 **처음부터 끝까지 정독**하고, 그 설계서의 원칙과 Stage 1~7 순서를 엄격히 따라 구현·검증하라.

## 절대 금지 사항 (위반 시 즉시 중단)
1. **PR #145 (`integration/final-demo-60hz-e2e`)를 기준선으로 쓰거나 통째로 병합하지 마라.**
2. **야매 시연 패치 절대 재도입 금지:**
   - 녹화 지름길(`--preplace`, `--park-vehicle`, `preloaded_handoffs`, `equipment_start`, `tools/demo/run_final_demo.py`) 금지
   - `locations.yaml` 정차 좌표 임의 전진 변조 및 `tool_rack_backout()` 땜질 금지
   - `nav2_omni_60hz.yaml` 신설 및 `move_to_server.py`의 `NavigateThroughPoses` 우회 금지
   - 8개 파일 산발 타임아웃 하드코딩, `terminal_alignment` 드리프트 완화, `EquipmentClient.send` 취소 가드 삭제 금지
   - **PR #123** 완전 무시, `main` 직접 병합 금지

## 작업 기준선 및 필수 구현 7대 항목
1. **기준선:** `origin/integration/final-demo-verified` (PR #144, `5ceb63f`)에서 새 브랜치 **`integration/v2-clean-demo`** 를 분기하고, `origin/fix/timeline-reset-two` (PR #146, `766230e`)를 먼저 병합한다.
2. **#145 선별 이식 (9건만 클린 이식):** 설계서 3.1절에 명시된 진짜 60 Hz 물리·런타임 버그 수정 9건(`worker_tray_scan.py` Replicator 재사용, `coop_task_runner.py` OmniGraph 분리, `toolbox_grasp/runtime.py` NameError, `arm_link.py`/`tray_insert.py` 홈 재파지·고정각 닫기, `equipment_link.py` `_RollingMat`/도크 정렬, `physics_lidar.py` `_footprint_exits`, `detect_server.py` `default_slot`, `vehicle_interlock.py` `max_pose_wall_s` + `toolbox_pose.py` 5s, 선택적 `--render-every`/`loop_profile.py`)만 선별해 클린 커밋으로 이식한다.
3. **60 Hz 속도·타임아웃 중앙화:** Nav2는 `nav2_validated_forward.yaml` 단일 기준, 팔·그리퍼 파라미터는 `repair_common/config/manipulation/motion.yaml` 통합, 타임아웃·신선도는 `repair_common/config/timing.yaml`로 일원화한다.
4. **쓰레기통(`waste`) 완전 제거 & 공구상자 전용 정리:** `shop_design.usda`(`WasteBinVisual`) + `environment_setting_robot1_nav_05.usd`(`/World/ScrapStorage`) + `locations.yaml`/`skills.yaml`/`capabilities.yaml`/`cooperative_policy.yaml`/HMI에서 `waste`·`waste_wait`·`waste_route`·`bin`·`bumper_dispose`를 완전 제거하고 `shop.pgm`/`shop_collision.pgm`을 재생성한다. 정리(`CLEANUP`) 시 진열 3종·L/S 박스는 "작업자 직접 폐기(`worker_disposed`)"로 트레이와 원장에서 정리하고, **공구상자만 트레이 내 랜덤 직립 배치(`workbench_shuffle.py`) 후 회수**한다.
5. **차량 경로 점유 인터록 (#139 기반):** 로봇의 최종 이동 경로가 활성 차량 구역(`+0.75 m`)과 겹치면 그 구역 바로 앞 안전 지점에서 정지·대기(`WAITING`, `stop_confirmed`)했다가 차량 통과 후 자동 재개하도록 구현한다(구역 내부 점유 시 차량 출발 거절 fail-closed 유지).
6. **다중 로봇(3대) 충돌 방지/회피:** 병목 구역 예약 + `encounter_coordinator` 센서 주행 호환 및 로봇별 footprint(`robot3_safety.yaml` 포함) 활성화 + `local_escape` 공유 공간 우선권 정합 + LiDAR `Collision Monitor → DriveGate` 4계층을 완성·실검증한다.
7. **운반 수량 제한 & 협동 범퍼 Nav2 (`start_nav2`):**
   - 진열물품 3종은 1회 **1개** 제한, 흡착 `robot3`는 트레이 1회 적재 가능 조합(**`L×2`, `L×1+S×2`, `S×3`**)만 허용하도록 HMI(수량 선택기)·관제(`plan_batches == 1`)·`SuctionTransfer` 다중 적재 브리지를 완전 연결한다.
   - 협동 범퍼 운반은 `cooperative_policy.yaml` `use_nav2: true` (`start_nav2`: Nav2 집결 → 60 Hz 폐쇄사슬 대형 운반 → Nav2 `#143` 충전소 복귀)로 적용하고, 전환 시점의 OmniGraph 제어권 및 AMCL/DriveGate 정합을 검증한다.

## 진행 및 보고 규칙
- 각 Stage(1→7)마다 기능별 커밋을 남기고, 해당 Stage의 빌드/단위 테스트/60 Hz GUI 실검증 결과를 나에게 짧고 쉽게 중간 보고한 뒤 다음 Stage로 넘어가라.
- 단독 스크립트/CPU 테스트 통과를 물리 GUI 통과로 대체하지 말고, 최종 Stage 7에서 반드시 **HMI 요청 → 관제 FSM → Isaac 60 Hz GUI → DB/재고 반영 → 충전소 복귀** 전체 흐름을 검증하라.
```
