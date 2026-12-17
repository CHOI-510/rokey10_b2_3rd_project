# [최종 시연 통합 작업 위임서] Phase 2 — 관제 · 주행 · 웨이포인트 · 전 평가 PR(#134~#143) 통합 가이드

- **작성 시각:** 2026-12-17 23:55 KST
- **인수 대상:** 집 데스크톱(Home Desktop) 작업 AI 에이전트
- **현재 브랜치 / PR:** `integration/60hz-unified-manipulation` (Draft PR **#142** — **이 브랜치는 Phase 1 60 Hz 조작 검증 완료 기준선이므로 main에 직접 병합 금지**)
- **Phase 1 완료 기준선 코드 커밋:** `5e99ced` (`origin/main` `4b41b96` + PR #133 기반 위에서 60 Hz 물리 · 중앙 속도 설정 · 진열물품 3종 · #114 작업자 트레이 스캔 · #111 공구상자 회수 · #79 흡착 · 범퍼 3열 에셋/지도 · 순수 메카넘 협동 운반 **Gate 0~4 60 Hz GUI 물리 실검증 100% PASS**)
  - Phase 1 세부 이력은 같은 폴더의 `docs/handoff/HANDOFF_60HZ_UNIFIED_INTEGRATION.md`를 함께 참고할 것.

---

## 0. 데스크톱 AI가 시작하자마자 해야 할 첫 명령 (기준선 보호)

현재 이 브랜치(`integration/60hz-unified-manipulation`)의 실행 코드는 **60 Hz GUI 물리 검증이 100% 끝난 깨끗한 상태(`5e99ced` + 본 문서 커밋)** 다.
기존 코드를 절대 훼손하지 않도록 **반드시 새 누적 통합 브랜치를 분기해서** Phase 2 작업을 시작하라:

```bash
git fetch origin --prune
git checkout integration/60hz-unified-manipulation
git pull --ff-only origin integration/60hz-unified-manipulation

# Phase 2 최종 통합 작업 브랜치 생성
git checkout -b integration/final-demo-verified
```

> **최우선 보존 원칙 (절대 위반 금지):**
> 1. **현장 담당자(Phase 1)가 60 Hz에서 실제 물리 성공시킨 코드(`5e99ced`)가 구현 기준선이다.**
> 2. 원본 **PR #111 · PR #114 · PR #132**는 이미 `5e99ced`에 60 Hz 최적화 형태로 통합·검증되어 있으므로 **다시 병합하거나 원본 파일로 덮어쓰지 마라.**
> 3. **PR #123**(`[병합 금지] feat-122-retail-tray-demo`)은 완전히 무시하라.
> 4. **PR #135**는 **PR #139**에 이미 포함되어 있고, **PR #138**은 **PR #136**에 이미 병합되어 있으므로 별도 중복 병합하지 마라.
> 5. 병합 시 파일 전체 `--ours` / `--theirs` 선택을 금지하며, 아래 **3장(사전 Dry-Run으로 검증된 충돌 해결 레시피)** 대로 기능별 결합하라.

---

## 1. 사용자 요구사항 원문 및 최종 확정된 4대 의사결정

### 1.1 사용자 핵심 지시 사항
1. **협동 범퍼 운반(`front_bumper`)은 Nav2가 아닌 순수 메카넘으로 동작 유지:**
   - 당장은 1차 시연에서 검증 완료된 메카넘 대형 제어(`use_nav2: false`, `start` 모드)를 그대로 유지한다.
2. **단건/일부만 구현된 운반 기능의 HMI(GUI/Web) 사용 제어 및 PR 명시:**
   - 지금 새로운 다중 적재 백엔드 기능을 추가 개발하지 않는다.
   - **한 작업에 한 물품만 적재·하역하는 것만 관제에 구현된 품목은 HMI에서 해당 작업 요청 시 물품 1개만 선택 가능하게 막고**, **한 작업 요청으로 여러 개 픽앤플레이스가 이미 관제에 구현된 품목은 복수 선택이 가능하게 유지**한다. 미구현/제한 사항은 최종 통합 PR 본문에 명확히 기재한다.
3. **2대 이상의 로봇이 동시에 움직일 때 충돌 방지가 잘 되는지 확인:**
   - 관제 예약/대기점(`reservations.py`), 통로 교행 양보(`encounter_coordinator.py`), 국소 탈출(`local_escape.py`), PhysX LiDAR 적재물 자기필터링 + `Collision Monitor` → `Drive Gate`가 60 Hz 다중 로봇 동시 주행에서 정상 작동하는지 실검증한다.
4. **전 평가 필수 PR 통합 (사용자 최종 확정):**
   - 아래 4개 의사결정 질의에 대해 사용자가 최종 확정한 지시다:
     - **결정 1 (PR 범위 — #136, #140 포함 전수 통합):** *"둘 다 평가항목이라 추가해"* → **PR #134 + #141 + #143 + #137 + #139 + #140 + #136**을 모두 통합하고 기본 활성화(ON)한다.
     - **결정 2 (HMI 단건/복수 선택 기준):** *"단건이라고 한건, 한 작업에 한 물품만 적재하거나 내려놓는 것만 구현이 됐다면 해당 작업 요청은 물품 하나만 가능하게 하고, 박스나 공구박스처럼 여러개 픽앤플레이스가 구현이 됐으면 가능하게 해."* → 아래 **2.2절의 코드 전수 조사 결과**대로 정확히 HMI 게이팅을 구현한다.
     - **결정 3 (리프트 구역 침범 방지 웨이포인트):** *"리프트 구역을 침범하며 움직이지 않게 웨이포인트가 이미 적용이 됐다면 너가 말한대로만 추가해."* → 조사 결과 **리프트 구역 비침범 웨이포인트가 아직 미적용 상태임이 확인되었으므로 아래 2.3절 설계대로 반드시 추가**한다.
     - **결정 4 (진행 방식):** Phase 1 백업 유지 및 데스크톱에서 본 위임서 기준으로 이어서 구현·실검증 진행.

---

## 2. 사전 코드 정밀 조사로 밝혀낸 핵심 설계 지침 (데스크톱 구현 필수 사항)

### 2.1 협동 범퍼 운반(`front_bumper`) 메카넘 유지 및 관제 연동 체크포인트
- `5e99ced`에 이미 반영 완료된 상태:
  - `repair_common/config/cooperative_policy.yaml`: `use_nav2: false`
  - `robotics/repair_manipulator/repair_manipulator/cooperative_bridge_server.py`: `use_nav2` 기본값 `False` (`coop_task_runner.py --mode start` 호출)
  - 범퍼 3열(`y = 3.10, 4.30, 5.50`, `x = -7.25`) 모두 `Front_Bumper.usd` + 손잡이(`TransportHandle_neg/pos`) + 전용 거치대 통일, 최전방 범퍼 깊이 우선 선택(`seg_bumper_infer.py`), `coop_stage_leader (-8.49, 0.90, 1.571)` / `coop_stage_follower (-6.01, 0.90, 1.571)`, `shop.pgm` / `shop_collision.pgm` 재생성 완료.
- **데스크톱 관제 통합 시 반드시 확인/보완할 2가지:**
  1. **`DriveGate` / OmniGraph `cmd_vel` ↔ `coop_task_runner` 바퀴 제어권 간섭 확인:**
     - 일반 관제 실행(`run_sim.py`)에서는 `robot1`, `robot2`의 주행 OmniGraph(`/robotN/cmd_vel` 구독)와 `DriveGate`가 켜져 있다.
     - `SkillExecutor.coop_locked == True`(협동 메카넘 실행 중)일 때 Nav2/OmniGraph 쪽에서 속도 `0` 명령을 매 스텝 바퀴 관절에 덮어써서 `MecanumFormationDriver.apply_wheel_actions()`와 싸우지 않는지 반드시 실주행으로 확인하라. 만약 간섭이 있으면 `coop_locked` 동안 해당 로봇의 OmniGraph wheel controller 입력을 뮤트하거나 `coop_runner.step()`이 바퀴 목표 속도를 최종 소유하도록 보장하라.
  2. **동선 자동 대피(`evacuation.py`) 및 복귀 후 AMCL 정합:**
     - GUI/Web에서 `범퍼 공급` 클릭 시 `ops.bumper_request()`가 `bumper_route_west / bumper_route_road / bumper_route_rack` 안의 `robot3`를 `refuge_west` 또는 `refuge_east`로 대피시킨 뒤 협동 운반을 시작하고, 완료 후 `robot1/2`가 메카넘으로 `charge_A/B`에 복귀했을 때 센서 오도메트리/AMCL 위치가 정상 유지되는지 확인하라.

### 2.2 품목별 실제 관제 다중 픽앤플레이스 구현 현황 & HMI(`worker_gui.py`, `app.js`) 제어 명세
현재 `applications/repair_gui/repair_gui/worker_gui.py`(`_control_tabs` / `on_request`)와 `applications/repair_web/web/app.js`(`buildForms` / `renderOps`)는 7개 품목을 아무 제약 없는 다중 체크박스로 열어 두고 있다. 백엔드 코드를 전수 조사한 **실제 구현 현황**은 다음과 같다:

| 품목군 | 백엔드(관제 + `manipulator_bridge`) 실제 구현 상태 | HMI(`worker_gui.py` & `app.js`) 적용 규칙 |
|---|---|---|
| **공구상자 2종**<br/>(`toolbox_A`, `toolbox_B`) | **복수 선택 구현됨 (`real` 프로필):** `control_node.on_work_request` → `ScenarioRunner`에서 `toolbox_A + toolbox_B` 동시 요청 시 `robot1`·`robot2` 배정 픽앤플레이스 공급이 동작하며, 회수(`ToolboxCleanupRunner`)도 등록된 복수 공구상자 순차 회수 및 1대 2슬롯 배치 회수(`toolbox_batch_pick/return`)가 구현되어 있음.<br/>*(주의: `isaac_slots` 프로필일 때만 `ops._request` 339행 `len(items) != 1` 제한이 있음)* | **`toolbox_A`와 `toolbox_B` 동시 체크 허용!**<br/>(단, 아래 단건 전용 품목과는 한 요청에 섞지 못하게 분리) |
| **진열물품 3종**<br/>(`engine_oil`, `washer_fluid`, `bulb_box`) | **단건(1회 1개)만 구현됨:** `retail_supply.py`(`request_error`)가 `len(items) != 1`을 즉시 거절하며, `RetailPick`도 `executor.held` 단일 적재만 수행함. 또한 `skills.yaml`에 품목당 고정 Prim 1개(`EngineOil_L1_C4_Front`, `WasherFluid_L1_C6_Front`, `Box_1_0`)만 연결됨. | **진열물품 중 하나를 체크하면 다른 모든 품목 체크박스를 비활성화(1회 1품목 단독 요청만 가능)** + 툴팁/안내로 `"진열물품은 1회 1품목 단건 요청만 지원됩니다"` 표시. |
| **흡착 재고박스 2종**<br/>(`stock_box_s`, `stock_box_l`) | **관제 연동은 단건(1회 1개)만 구현됨:** 독립 시험 스크립트(`suction_multibox.py` #79)에는 다중 박스가 있으나, **관제 브리지인 PR #134(`stock_supply.py` + `arm_skills/suction_transfer.py` + `control_node.py` 475행)는 `len(items) != 1`을 명시적으로 거절(`"재고 박스 공급은 한 번에 한 개만 요청할 수 있습니다"`)**하며 흡착 로봇도 `robot3` 1대뿐이고 `SuctionTransfer`도 단일 `executor.held` + 품목당 고정 Prim 1개(`StockBox_1_1_1_L`, `StockBox_1_1_4_S`)만 처리함. | 백엔드 다중 적재 추가 개발 금지 원칙에 따라, **`stock_box_s` 또는 `stock_box_l` 체크 시 다른 모든 품목 체크박스를 비활성화(1회 1개 단독 요청만 가능)**.<br/>*(참고: `공구상자` 요청 직후 `재고박스`를 별도 단건으로 연속 요청하면 `robot1`과 `robot3`가 병렬로 동시 주행·작업함 — 안내 문구로 명시!)* |
| **운영 명령 버튼**<br/>(`범퍼 폐기`, `보충`, `정리`) | `bumper_dispose: false`, `assist: false`, 일반 폐기 `cleanup: false`. 오직 **등록된 공구상자 인계가 있을 때의 `공구상자 회수(ToolboxCleanupRunner)`** 만 지원됨. | `범퍼 폐기`·`워셔액/엔진오일 보충` 비활성 유지 + 선택된 정비구역 세션(`sessions.handoffs`)에 회수할 공구상자(`toolbox_A/B`)가 없거나 비공구상자 품목만 있을 때는 `정리` 버튼 비활성화 및 사유 표시. |

- **최종 통합 PR 본문 필수 명시 사항:** 위 표의 `[다중 요청 지원(공구상자 A+B) vs 단건 전용 HMI 제한(진열물품 3종 · 관제 흡착 재고박스 S/L) 및 미지원 운영 명령]` 내역을 PR 본문에 반드시 문서화하라.

### 2.3 [중요 발견] 리프트 1 · 리프트 2 구역 침범 방지 웨이포인트 추가 설계
- **사전 조사로 확인된 문제점:**
  1. 최신 **PR #143**(`feat-charge-return-waypoints`)은 **충전소 복귀(`charge_A / charge_B / charge_C`)** 시 `charge_A_wait (-8.5, -6.8, 1.571)`, `charge_B_wait (-6.0, -6.8, 1.571)`, `charge_C_wait (-3.5, -6.8, 1.571)`을 경유하는 `NavigateThroughPoses`만 구현했다.
  2. `robotics/repair_navigation/maps/shop_collision.pgm`을 실제 픽셀 단위로 검사한 결과, **리프트 1 구역(`x ∈ [-3.5, -0.2], y ∈ [0.8, 5.5]`)과 리프트 2 구역(`x ∈ [7.2, 10.8], y ∈ [0.8, 5.5]`) 내부는 좌우 기둥 몇 칸(`3/320` 셀)만 막혀 있고 가운데 차량 작업 바닥이 전부 빈 공간(`254`)** 으로 열려 있다!
  3. 이 때문에 경유지 없이 Nav2 `GridBased`(A*)를 호출하면:
     - `stock (-7.14, -1.54) ↔ lift_2_tray (12.59, 1.53)` 주행 시 **리프트 2 앞/하부를 대각선으로 침범**하고,
     - `lift_1_tray (1.54, 1.52) ↔ lift_2_tray (12.59, 1.53) / waste (16.89, 4.17)` 주행 시 **리프트 2 두 기둥 한가운데(`y ≈ 1.5..3.0`)를 그대로 관통**하며,
     - `lift_1_tray / lift_2_tray → stock / charge_*_wait` 이탈 시에도 **리프트 1·2 구역 코너를 깎아 침범**한다.
- **해결 설계 (PR #143의 `NavigateThroughPoses` 메커니즘 확장):**
  - `robotics/repair_navigation/repair_navigation/charge_return.py` (및 `move_to_server.py`)의 경유지 경로 생성기를 일반화하여, 기존 충전소 복귀 경유지 계약을 100% 보존하면서 **리프트 작업대 진출입 복도 경유지**를 자동 삽입하라:
    1. **리프트 작업대 진입 시:**
       - 목적지가 `lift_1_tray (1.5386, 1.5153)`이고 로봇 현재 위치가 `lift_1` 진입로 밖(예: `y < 0.2` 또는 `not (0.4 <= cur_x <= 2.6)`)이면 → **`lift_1_wait (1.5386, 0.0483, +1.571)`** 을 선행 경유지로 추가.
       - 목적지가 `lift_2_tray (12.5873, 1.5274)`이고 로봇 현재 위치가 `lift_2` 진입로 밖(예: `y < 0.2` 또는 `not (11.5 <= cur_x <= 13.7)`)이면 → **`lift_2_wait (12.6873, 0.0483, +1.571)`** 을 선행 경유지로 추가.
    2. **리프트 작업대(또는 상단 구역 `cur_y > 0.6`)에서 타 구역으로 이탈 시:**
       - 현재 로봇이 `lift_1` 측(`0.3 <= cur_x <= 6.2, cur_y > 0.6`)에 있고 목적지가 해당 구역 밖이면 → 남쪽 주 통로 출구 **`(1.5386, 0.0483, -1.571)`** 을 첫 경유지로 추가.
       - 현재 로봇이 `lift_2` 측(`11.4 <= cur_x <= 15.2, cur_y > 0.6`)에 있고 목적지가 해당 구역 밖이면 → 남쪽 주 통로 출구 **`(12.6873, 0.0483, -1.571)`** 을 첫 경유지로 추가.
       - 만약 이탈 목적지가 충전소(`charge_A/B/C`)라면 **`[lift_X_exit, charge_Y_wait, charge_Y]` 순서의 다중 경유지 리스트**로 `NavigateThroughPoses`를 실행!
    3. **통과 반경 주의:** 충전소 직전 정렬점(`charge_*_wait`)은 PR #143 계약대로 반경 `0.10 m` 통과 확인을 유지하고, 복도 통과 경유지(`lift_1_wait`/`lift_2_wait`)는 부드러운 주행을 위해 `0.20~0.30 m` 반경 통과(또는 `charge_return.xml` `RemovePassedGoals`와 정합)로 설정하여 멈칫거림이나 통과 미관측 오판이 없도록 주의하라.

---

## 3. 권장 5단계 누적 병합 순서 및 사전 검증된 충돌 해결 레시피

PR 간 의존성과 충돌 범위를 모두 대조한 가장 안전한 병합 순서다. **각 Stage마다 기능별 커밋을 남기고 빌드/테스트를 확인**해 문제 발생 시 즉시 원인을 특정할 수 있게 하라.

### Stage 1: 주행 · 단건 흡착 · 충전소 웨이포인트 직렬 체인 (`PR #134 → #141 → #143`)
- `origin/feat-charge-return-waypoints` (`e872d25`)는 이미 `PR #134 (a17f578)`와 `PR #141 (286fa37)`을 직렬 조상(fast-forward ancestor)으로 100% 포함하고 있음을 `git merge-base --is-ancestor`로 확인 완료했다.
- 따라서 `git merge --no-ff origin/feat-charge-return-waypoints` 한 번으로 세 PR이 모두 들어오며, **텍스트 충돌(`UU`)은 정확히 아래 3개 파일뿐**이다 (사전 Dry-Run 확인 완료):

1. **`isaacpjt/repair_shop/run_sim.py` (78~98행 부근):**
   - **해결법:** 우리 `HEAD`의 `simulation_rates(cfg)` 60 Hz 물리/렌더링 프레임 제한(`kit_args` `rateLimitFrequency`) 블록과, `#134`의 `if args.stock_validation ... cfg['stock_validation'] = args.stock_validation` 블록을 **둘 다 순서대로 보존**하라. (하단 `spawn_world(cfg)`의 60 Hz dt 출력도 그대로 유지 확인.)
2. **`isaacpjt/repair_shop/suction/multi_box_plan.py` (148~157행 부근):**
   - **해결법:** `WORKER_TRAY_COLUMNS = (1.68, 1.96, 1.38)` (우리 60 Hz 보정값)을 반드시 유지하고, 함수 시그니처는 `suction_multibox.py`(위치 인자 호출)와 `suction_transfer.py`(키워드 인자 호출) 양쪽 모두 호환되도록 **`*` 없이** 아래와 같이 합쳐라:
     ```python
     def plan_worker_tray_slots(batches: list[list[str]],
                                bounds: tuple[float, float, float, float] = WORKER_TRAY_BOUNDS,
                                columns=WORKER_TRAY_COLUMNS, footprints=None) -> list[list[Placement]]:
     ```
3. **`repair_common/config/manipulation/skills.yaml` (`suction_single_box` / `suction_transfers`):**
   - **해결법 (치명적 물리 버그 예방):** `#134`의 `suction_single_box` 앵커와 `stock_box_l` / `stock_box_s`의 `observation: {center_m: ...}` 구조를 채택하되, **`suction_single_box.workbenches`의 `column_offsets_x_m`을 `[0.70, 1.02, 0.38]`에서 반드시 우리 60 Hz 실검증값인 `[0.78, 1.06, 0.48]`로 수정**하라!
     - 이유: `Tray1` 왼쪽 끝(`x = 0.90`)에 구형 `0.38`을 더하면 `x = 1.28`이 되어 `0.34 m` L박스가 `x = 1.11 m`까지 밀려 트레이 턱 간섭 및 60 Hz IK 실패가 발생함을 Gate 3에서 이미 실증했다(`0.90 + [0.78, 1.06, 0.48] = [1.68, 1.96, 1.38]`).
- **자동 병합 파일 추가 점검:**
  - `repair_common/config/locations.yaml`: 우리의 `coop_stage_leader/follower (y=0.90)`, `#134`의 `stock_approach` 구역, `#143`의 `charge_A/B/C_wait` 세 항목이 모두 살아있는지 확인.
  - `isaacpjt/repair_shop/arm_skills/suction_transfer.py`: 60 Hz 환경에서 `--stock-validation`으로 `stock_box_l` 및 `stock_box_s` 관제 공급을 실검증한 뒤, 안전과 성공이 확인되면 일반 시연 실행(`--stock-validation` 없이 실행되는 `#136` 기본 런처)에서도 동작하도록 `skills.yaml`의 `arm_path_surveyed: true` 전환 여부를 확정하라! **(매우 중요: `arm_path_surveyed: false`인 채로 일반 시연 명령을 띄우면 `control_node.py`가 `UNSUPPORTED: 미검증 흡착 경로는 시뮬레이션 stock_validation이 필요합니다`로 재고박스 요청을 거절한다!)**

### Stage 2: 작업대 랜덤 재배치 (`PR #137`, `origin/feat-workbench-cleanup-shuffle`, `ce1bf5e`)
- 변경 파일이 작음(+283줄: `workbench_shuffle.py`, `run_sim.py`, `ops.py`, `names.py`).
- 기본값 `REPAIR_WORKBENCH_SHUFFLE=1` 유지.
- `run_sim.py`와 `ops.py` 병합 시 기존 공구상자 회수(`ToolboxCleanupRunner`, #111 기반) 실행 직전에 `/sim/workbench_shuffle/{workplace}` 서비스가 정상 호출되고, 재배치된 공구상자가 60 Hz 비전 스캔 및 팔 도달 범위 안에서 정상 회수되는지 확인하라.

### Stage 3: 차량 바닥 유도선 및 경로 점유 인터록 (`PR #139`, `origin/feat-135-vehicle-path-interlock`, `fc2206b`)
- **주의:** `PR #135`가 이미 포함되어 있으므로 `#139`만 병합한다.
- 주요 파일: `equipment_link.py`, `spawn.py`, `vehicle_guides.py`, `run_sim.py`, `equipment.py`, `reservations.py`, `vehicle_interlock.py`, `status_monitor.py`, `clients.py`, `control_node.py`, `equipment.yaml`, `names.py`.
- `spawn.py` 병합 시 우리가 `5e99ced`에서 수정한 **범퍼 3열 스폰 로직과 2 mm 평면 패드 캡 설정**이 지워지지 않게 주의하라.
- 차량 주행 중 신규 로봇 이동 예약 전역 차단, 차량 경로 상 로봇 점유 시 차량 출발 거부 및 GUI 경고가 정상 동작하는지 확인하라.

### Stage 4: 작업자 확인 기반 팔 실패 수동 복구 (`PR #140`, `origin/feat/operator-assisted-recovery`, `f143062`)
- 주요 파일: `repair_interfaces/msg/{OperatorRecovery,RobotState,SystemStatus}.msg`, `repair_interfaces/CMakeLists.txt`, `operator_recovery.py`, `runtime_preflight.py`, `scenario_fsm.py`, `ops.py`, `clients.py`, `control_node.py`, `status_monitor.py`, `evacuation.py`, `retail_supply.py`, `manipulator_bridge.py`, `worker_gui.py`, `app.js`, `names.py`.
- **필수 빌드 지침:** ROS 메시지(`.msg`)가 변경되므로 병합 즉시 `repair_interfaces`를 포함해 워크스페이스 전체를 `colcon build`하고 새 `install/setup.bash`를 source해야 한다(멀티 PC 실행 시 모든 PC 동일 SHA 재빌드 필수!).
- `scenario_fsm.py` 병합 시 Stage 1(`#134`)의 `stock_supply.scan_and_pick` 분기와 `#140`의 `WAIT_OPERATOR` / `MANUAL_SUCCESS` 복구 분기가 둘 다 누락 없이 결합되도록 주의하라.

### Stage 5: 멀티 PC Stop/Play 세션 · DB 자동 초기화 (`PR #136`, `origin/feat-simulation-reset`, `c809124`)
- **주의:** `PR #138`이 이미 포함되어 있으므로 `#136`만 병합한다.
- 주요 파일: `tools/system_v2/{run,demo_distributed,demo_timeline}.py`, `tools/simulation/reset_database.py`, `repair_common/repair_common/demo_session.py`, `isaacpjt/repair_shop/run_sim.py`, `operations/repair_database/repair_database/db.py`, `control_node.py`, `up.launch.py`, `web.launch.py`, `app.js`, 비전 `demo_session.py`, `detect_server.py`.
- **[사전 규명 완료] #136의 가장 중요한 통합 차단점 및 해결 방법:**
  - **원인:** `PR #136`의 `tools/system_v2/run.py`(97~110행)는 `--apply-demo-inventory`나 `--db-path`를 주면 `demo_timeline_reset`을 꺼버리거나 에러를 내며, 대신 자체 private DB를 `load_inventory()`(`repair_common/config/inventory.yaml`의 `inventory:` 섹션)로 시드 및 Stop→Play 복원한다. **그런데 현재 `inventory.yaml`의 `inventory:` 섹션에는 `front_bumper: 1`을 제외한 모든 품목(`toolbox_A/B`, `bulb_box`, `engine_oil`, `washer_fluid`, `stock_box_s/l`)의 `count`가 `0`으로 되어 있고 시연 수량은 같은 파일 아래쪽 `demo:` 섹션에만 들어 있다!**
  - **해결:** `demo_timeline.py` / `demo_distributed.py`(및 Stop→Play 시 DB 초기화 경로)가 시연 세션 DB를 생성·초기화할 때 `inventory.yaml`의 **`demo:` 시연 초기 재고**(또는 실제 장면에 존재하는 시연 가용 수량)로 초기화되도록 호환 수정하라(단순히 재고 옵션을 빼서 재고가 0이 되거나, 반대로 `--apply-demo-inventory` 때문에 Stop/Play 초기화가 꺼지는 일이 절대 없어야 함!).
  - **세션 초기화 시 상태 잔류 점검:** Stop→Play로 새 generation이 시작될 때 ① `#140`의 `WAIT_OPERATOR` 대기 상태, ② `#139`의 차량 경로 잠금(`vehicle_interlock` / `reservations`), ③ `#137`의 `/sim/workbench_shuffle/{workplace}` 서비스 등록이 깨끗하게 초기화·재등록되는지 반드시 확인하라.

### Stage 6: 리프트 구역 비침범 웨이포인트(2.3절) + HMI 품목 선택 게이팅(2.2절) 적용
- Stage 1~5 병합이 끝난 위에서:
  1. `repair_navigation`(`charge_return.py` / `move_to_server.py`)에 **2.3절의 리프트 1·2 구역 침범 방지 복도 경유지(`lift_1_wait`, `lift_2_wait`)** 를 추가한다.
  2. `worker_gui.py` 및 `app.js`에 **2.2절의 다중/단건 품목 선택 게이팅**(공구상자 A+B는 복수 체크 허용, 진열물품 3종 및 재고박스 S/L은 1회 1개 단독 체크만 허용, 미지원 운영 버튼 잠금)을 반영한다.

---

## 4. 빌드 · 정적 검사 · 60 Hz 실검증 체크리스트 (최종 합격 기준)

**단독 Python 스크립트나 CLI 직접 호출 성공만으로는 최종 합격이 아니다.** 반드시 **관리자 GUI 또는 작업자 Web 요청 → 관제 FSM → Nav2 웨이포인트 주행 → 60 Hz 로봇팔/비전/흡착/협동 실행 → DB/재고/예약 반영 → 복귀** 전체 사이클로 검증하라.

### 4.1 빌드 및 정적/단위 검증
```bash
# 1. ROS 워크스페이스 전체 빌드 (#140 repair_interfaces 메시지 변경 포함)
colcon build --symlink-install
source install/setup.bash

# 2. 장면 · 충돌 지도 · 자산 정합성 검사 (불일치 0 확인)
python3 tools/layout/check_shop.py

# 3. 단위 테스트 (기존 40개 + #136 DB 리셋 + #143 경유지 + HMI/관제 테스트)
pytest
git diff --check
```

### 4.2 60 Hz Isaac + 관제 + HMI 필수 실검증 시나리오 (7종)
1. **공구상자 공급 & 랜덤 재배치 회수 (#111 + #137):**
   - HMI에서 `toolbox_A`(및 `toolbox_A + toolbox_B` 복수 선택) 요청 → 리프트 구역 침범 없이 이동 → 비전 검출·파지·Pocket 수납·작업대 배치 → 정비 완료 및 `정리` 요청 → `#137` 작업대 랜덤 재배치 작동 확인 → 재검출·회수·선반 복귀·`#143` 충전소 경유지 복귀 확인.
2. **진열물품 3종 공급 & 작업자 트레이 빈자리 배치 (#131 + #114):**
   - HMI에서 진열물품 체크 시 타 품목 동시 체크 차단 확인 → `engine_oil` / `washer_fluid` / `bulb_box` 단건 요청 → 선반 파지 → 작업자 트레이 45° 사선 스캔(기존 물품 점유 시 빈 슬롯 회피 배치) → `#143` 충전소 경유지 복귀 확인.
3. **`robot3` S/L 단건 흡착 공급 (#134 + 60 Hz 보정):**
   - HMI에서 재고박스 체크 시 단건만 선택 가능 확인 → `stock_box_l` 및 `stock_box_s` 각각 관제 요청 → 전방 RGB-D 스캔 → `stock_approach` 구역 잠금 및 동적 접근 → 상면 재관측 → 흡착·후진(`Drive Gate` 통과)·Pocket 적재 → 리프트 구역 비침범 주행 → Pocket 재관측·작업대(`[0.78, 1.06, 0.48]` 보정 컬럼) 하역 → 충전소 경유지 복귀 확인. **(통과 후 `skills.yaml`의 `arm_path_surveyed: true` 반영 확인!)**
4. **2~3대 로봇 동시 주행 충돌 방지 & 리프트 구역 비침범 (#134 + #141 + #143 + 추가 경유지):**
   - HMI에서 `toolbox_A`(`robot1`) 요청 직후 `stock_box_s`(`robot3`) 연속 요청(또는 `toolbox_A + toolbox_B`로 `robot1 + robot2` 동시 출발) → ① 리프트 1·2 차량 구역 침범 없음, ② 좁은 복도 마주침 시 `Encounter` 측면 양보·교행 작동, ③ 동일 작업대 도착 시 후행 로봇 `lift_1_wait` 대기, ④ 적재 후 `robot3` LiDAR 자기 박스 오인식 없이 외부 장애물만 감속/정지, ⑤ `charge_A/B/C_wait` 경유 동시 복귀 무충돌 확인.
5. **순수 메카넘 2대 협동 범퍼 운반 + 자동 대피 (Gate 4 + 관제 연동):**
   - 동선에 제3 로봇 대기 상태에서 HMI `범퍼 공급` 클릭 → `evacuation.py`가 제3 로봇을 `refuge_west/east`로 대피 → `robot1 + robot2` 순수 메카넘(`use_nav2: false`)으로 최전방 범퍼 파지·29 m 무진동 이송·수령대 안착·충전소 복귀 확인.
6. **차량 바닥 유도선 및 차량-로봇 인터록 (#139):**
   - Isaac 화면에 리프트 1·2 바닥 유도선 표시 확인 → 로봇이 차량 경로 점유 중일 때 차량 입고 거부 및 경고 확인 → 경로 비점유 시 차량 입출고 진행 및 운행 중 신규 로봇 이동 명령 차단 → 도착 후 해제 확인.
7. **팔 실패 작업자 수동 승인 복구 (#140) & Stop/Play 초기화 (#136):**
   - 팔 실패 유도 시 `WAIT_OPERATOR` 전환 및 관리자 GUI 배너 확인 → 물체 수동 조치 후 `수동 성공` 승인 → 다음 주행/복귀 단계 정상 이어짐 확인.
   - 일반 시연 실행에서 초기 시연 재고 정상 로드 확인 → 작업 중 Pause→Play 상태 유지 확인 → Stop→Play 시 물리 장면·DB 재고·예약·`WAIT_OPERATOR`·차량 잠금이 깨끗하게 초기 상태로 복원되고 재실행 성공하는지 확인.

---

## 5. 최종 통합 결과 보고 및 PR 작성 양식

검증이 완료되면 PM 승인 전 `main`에 직접 병합하지 말고, `integration/final-demo-verified` 브랜치로 최종 통합 PR을 올리며 본문에 아래 내용을 반드시 포함하라:

1. **관제 연결 추적표:** 기능별(공구상자 A/B 공급, 공구상자 회수 #111+#137, 작업자 트레이 빈자리 배치 #114, S/L 단건 흡착 공급 #134, 진열물품 3종 #131, 앞 범퍼 순수 메카넘 협동 운반) `HMI 요청 → 관제 FSM → 실제 Action/서비스 → 활성화 설정 → 실검증 결과`.
2. **PR별 통합 및 검증 상태표:**
   | PR/기능 | 원본 SHA | 이식 커밋 | 기존 60Hz 성공 기능 보존 | 신규 기능 적용 | 기본 ON | 실제 검증 상태 (Isaac/CPU 구분) | 증거 / 남은 제약 |
   |---|---|---|---|---|---|---|---|
   | Phase 1 (60Hz 조작 기준선) | `5e99ced` | | | | | | |
   | #134 + #141 + #143 (+리프트 회피 경유지) | `a17f578` / `286fa37` / `e872d25` | | | | | | |
   | #136 (+#138) Stop/Play 초기화 | `c809124` | | | | | | |
   | #137 작업대 랜덤 배치 | `ce1bf5e` | | | | | | |
   | #139 (+#135) 차량 유도선·인터록 | `fc2206b` | | | | | | |
   | #140 작업자 수동 승인 복구 | `f143062` | | | | | | |
3. **HMI 지원 범위 및 단건/미지원 잠금 명세:**
   - 다중 선택 허용: `toolbox_A + toolbox_B`
   - 단건(1회 1개) 요청 전용 잠금: 진열물품 3종(`engine_oil`, `washer_fluid`, `bulb_box`), 관제 흡착 재고박스(`stock_box_s`, `stock_box_l`) — 다중 로봇 병렬 시연은 단건 연속 요청으로 수행
   - 비활성화(미구현): `범퍼 폐기`, `워셔액/엔진오일 보충`, 비공구상자 폐기 `정리`
