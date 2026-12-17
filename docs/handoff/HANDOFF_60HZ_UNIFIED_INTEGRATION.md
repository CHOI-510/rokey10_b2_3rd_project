# [병합금지 · 작업 위임 인수인계서] 60 Hz 공통 물리 주기 통합 · 중앙 모션 설정화 · 전 조작 기능 검증

> [!CAUTION]
> **병합 금지 (DO NOT MERGE YET):**
> 이 브랜치(`integration/60hz-unified-manipulation`)와 PR은 교육장 마감으로 인해 **집 데스크톱 환경의 AI 에이전트가 즉시 이어서 마지막 Gate 4(2대 협동 범퍼 운반 60 Hz GUI E2E) 검증을 마무리**할 수 있도록 올린 작업 위임(WIP/Draft) PR입니다.
> - **저장소 내 인수인계 문서 원본:** `docs/handoff/HANDOFF_60HZ_UNIFIED_INTEGRATION.md`
> - **Gate 0 · Gate 1(6/6) · Gate 2(2/2) · Gate 3(흡착 다중 박스)**는 이미 **60 Hz 실시간 GUI 검증을 100% 통과**해 커밋되어 있으며, **Gate 4 최종 주행·안착 확인이 끝난 뒤에만** Draft(`병합금지`)를 해제하고 병합해야 합니다.

---

## 0. 집 데스크톱 AI 에이전트용 즉시 재개 지시문 (복사·붙여넣기용)

집 컴퓨터에서 AI 에이전트에게 아래 문장을 그대로 전달하면 맥락 손실 없이 즉시 이어서 작업할 수 있습니다:

```text
원격 브랜치 `integration/60hz-unified-manipulation` (및 이 Draft PR 본문)과 저장소 내 `docs/handoff/HANDOFF_60HZ_UNIFIED_INTEGRATION.md` 를 먼저 끝까지 정독해.
이미 Gate 0(단위/레이아웃), Gate 1(진열물품 3종 far/near 6/6 + PR #114 트레이 장애물 회피), Gate 2(공구상자 공급 + PR #111 반납), Gate 3(robot3 PR #79 다중 박스 흡착)의 60 Hz 실시간 GUI 검증은 모두 통과해 커밋되어 있어.
문서의 "5장. 집 데스크톱 AI가 이어서 수행할 남은 작업 (Gate 4 마무리 순서)"를 그대로 따라서:
1) 협동 범퍼 운반(robot1 + robot2, Nav2 제외한 1차 시연 순수 메카넘 `start` 모드)을 60 Hz `--gui` 로 실행해 파지 전 단순화된 팔 동작, 주행 덜컹거림 완화, 29 m 운반 후 `lift_1_tray`([4.30, 2.60]) 안착 및 충전소 복귀까지 검증·보정해 줘.
2) Gate 4 통과 후 60 Hz 공통 드라이브/롤러 보정이 Gate 1~3 에 회귀가 없는지 빠르게 스모크 확인하고, 통과하면 PR 본문을 최종 결과로 업데이트한 뒤 나에게 보고해 줘. (내가 확인하기 전까지 main 병합은 하지 마.)
```

---

## 1. 사용자 요구사항 전체 요약 (원본 설계 요구 + 실시간 GUI 피드백 지시사항)

### 1.1 원본 통합 목표 및 PR 관계
최신 `origin/main`(`4b41b967e5ebd308a664becc5f344fdb48059f30`, PR #133 병합본)을 기준선으로 하여 흩어진 PR들과 모든 조작 기능(진열물품 3종 · 공구상자 공급/반환 · 작업자 트레이 스캔 배치 · 흡착 다중 박스 · 2대 협동 범퍼)을 **공통 60 Hz 물리/렌더링 주기(PR #132)**에 맞춰 통합·검증하고, 각 파일에 흩어져 있던 로봇팔·주행 속도 및 조작 파라미터를 **`repair_common/config/manipulation/motion.yaml` 한곳에서 중앙 관리**하도록 정리한다.

1. **기준선 (`origin/main` `4b41b96` = PR #133 ← PR #131 진열물품 3종 v5 통합 완료본):**
   - **장면·에셋:** 2층 단일 선반(`Shelf1`, 윗면 `z = 0.860 m`, `levels: [1]`), `bulb_box` **100 mm 큐브**, `far` 줄 `+0.07 m` 뒷벽 이격 유지.
   - **그리퍼 하드웨어 통일 (승인 결정 1):** 2F-140 **2 mm 평면 패드 캡**(`pad_cap: flat`, `cap_layer_m: 0.002`, `cap_taper_m: 0.0`, 순개구 `124.5 mm`)을 투핑거 그리퍼 로봇 전체(`robot1`, `robot2` — 진열물품 · 공구상자 110 mm · 협동 범퍼 35 mm 손잡이 공통)에 통일 적용.
   - **진열 파지·운반·안착:** `carry_drop: false`(들고 당긴 높이 유지 직공전), `tilt_candidates_deg: [35, 0, ...]`, 정사각형 `bulb_box` 좌우 평행 축(`0°/180°`) 우선 파지 + 단축 후퇴 fallback + J0 `±360°` 회피 양방향 공전, 작업자 트레이 로봇 쪽 가장자리 배치(`near_edge_inset_m: 0.16`) + 바닥 접촉 감지(`touchdown_tol_m: 0.002`) 후 밀착 릴리스(`release_gap_m: 0.0`), `slot_provider` 훅 유지.
2. **PR #114 (`feat/worker-tray-scan-place`) 연결 (승인 결정 3):**
   - 작업자 트레이 45° 사선 깊이 스캔(`oblique_goal` + 깊이 점유 격자 + `plan_slot`, `ITEM_GAP_M = 0.05 m`)을 `RetailTrayPlace` / `RetailReplayPlace`에 기본 활성화(`tray_scan: true`)로 연동하되, 모바일 베이스 전진 주행은 기본 비활성(`allow_base_advance: false`) 유지. 외부 `slot_provider` 주입 시 외부 훅 우선.
3. **PR #111 (`feat/tray-cleanup-toolbox-return`) 선별 이식 (승인 결정 2):**
   - 구형 장면 바이너리 USD는 제외하고, 다중 가중치 스캔(`scan_inference.py`), 타 클래스 중복 억제(`suppress_cross_class(radius_m=0.06)`), 손목 `|q| > 270°` 되감기, `toolbox_unload_prelude.py`, `toolbox_regrasp_prelude.py`, `--return-to-shelf` 정리/반납 시퀀스를 V2 `main` 위에 충돌 없이 이식.
4. **범퍼 3열 에셋 통일 및 스캔 좌표 복원 (승인 결정 5):**
   - 장면의 손잡이 없는 구형 `RearBumper` + 구형 `Stand` 3줄(`y = 3.10, 4.30, 5.50`, `x = -7.25`)을 모두 비활성화하고, **3줄 모두 단위 구현된 `Front_Bumper` + 탈부착 운반 손잡이(`TransportHandle_neg/pos` + ArUco 마커) + 전용 안장 거치대**로 통일 조립(운반 대상은 맨 앞줄 `y = 3.10` `/World/coop_bumper`).
   - 앞 두 줄을 건너뛰게 만들던 잘못된 `coop_stage_leader` / `coop_stage_follower`(`y = 5.0`)를 원래 정면 스캔 대기 좌표 **`(-8.49, 0.90, 1.571)` / `(-6.01, 0.90, 1.571)`**로 복원하고 `seg_bumper_infer.py`가 깊이 기준으로 맨 앞줄 범퍼를 우선 선택하도록 보강, `shop.pgm` / `shop_collision.pgm` 갱신.
5. **흡착 로봇 (`robot3`) 60 Hz 호환 및 PR #79 시퀀스 유지:**
   - 초기 GT 프로토타입(`#67 suction_box_carry_test.py`)이 아니라 **사용자가 구현한 PR #79 다중 박스 CV 파이프라인(`suction_multibox.py`: `front_cv` → `top_cv` → 베이스 트레이 적재 & `tray_scan` `-Y` 밀착 정렬 → V2 복도 주행 → `Tray1` 재스캔 → `continuous_arc` + `front_down` 하역)**을 기준으로 강제 `1/240` 물리 주기 덮어쓰기를 제거하고 60 Hz 실시간 속도·렌더 주기·V2 `Tray1` 좌표를 맞춤.
6. **절대 제외 및 보호 범위 (승인 결정 4):**
   - **PR #123 (`feat-122-retail-tray-demo`):** 구현 전 상태이므로 **절대 수정·개선 금지 (무시)**.
   - 다른 팀원의 **PR #116 잠정 주행 좌표**(`tool_rack`, `lift_1_wait`, `bumper_rack_park_1`, `refuge_west`, `refuge_east` 등)는 임의 수정 금지.

### 1.2 실시간 GUI 검증 중 사용자가 추가 지시한 핵심 요구사항 (반드시 준수)
1. **Isaac Sim GUI "응답 없음" 프리징 및 팔 휘청거림 금지:**
   - 비전 추론(`subprocess`)이나 다중 시드 IK/충돌 탐색 동안 메인 스레드가 블로킹되면 GNOME이 창을 회색("응답 없음")으로 얼리고 직후 팔이 급출발하며 차체가 휘청거린다.
   - 추론 대기 중 `subprocess.Popen` + `world.render()` 펌핑으로 GUI를 25~30 FPS로 계속 갱신(물리 시간은 정지)하고, 60 Hz 1:1 실시간에 맞는 차분한 팔 속도(`empty_joint_speed: 0.72 rad/s`, `empty_cart_speed: 0.26 m/s`)와 연속 $C^2$ 5차 다항식(`run_joint_polyline`)을 유지할 것. **(이미 구현 및 검증 완료)**
2. **협동 범퍼 운반에서 Nav2 제외 (1차 시연 직접 메카넘 구동 유지):**
   - 사용자 지시 원문: *"협동운반에 Nav2 연결해놨어? 일단 제외하고 싶은데. 옮기는 과정이 아직 Nav2가 아니라 그냥 메카닉쪽에서 움직이는거일텐데 이건 유지해줘. 1차 시연을 위해 구현한 걸로 일단 적용해야해."*
   - `repair_common/config/cooperative_policy.yaml`(`use_nav2: false`) 및 `robotics/repair_manipulator/repair_manipulator/cooperative_bridge_server.py`(`use_nav2` 기본값 `False`)로 변경하여, 관제/브리지를 통하든 단독 실행하든 Nav2(`start_nav2`)를 타지 않고 **1차 시연 구현 그대로 충전소 출발 → 집결(`gather_drive`) → 파지 → 폐쇄사슬 운반(`transport`) → 안착(`seating`) → 퇴각·충전소 복귀(`returning`) 전 구간을 Isaac 직접 메카넘 구동(`start` 모드)**으로 수행하도록 유지할 것. **(반영 완료)**
3. **협동 범퍼 파지 전 불필요한 팔 동작 제거:**
   - 사용자 지시 원문: *"파지하기 위한 자세 중 불필요한 동작이 많은 것 같고..."*
   - ① 1차 ArUco 마커 인식에서 마커가 이미 화면 중앙 영역(`±20% W, ±22% H`) 안에 들어오면 불필요한 2차 재촬영 이동을 생략해 즉시 `pregrasp`로 진입하고, 가장자리에 걸려 재겨냥할 때도 위로 `+30 cm` 들어 올렸다 내리는(`q_hi`) 상하 왕복 없이 현재 높이에서 수평 이동만 수행하도록 개선.
   - ② `pregrasp` 도달 후 리더만 내려가고 팔로워가 가만히 기다렸다가 팔로워가 따로 내려가던 순차 대기를 없애고, `1.20 m` 떨어진 양쪽 손잡이로 **양팔이 동시에 수직 하강(`leader_slide` 내 양팔 동시 보간 → `grasp_close` 직행)**하도록 단순화. **(코드 반영 완료 — 집 PC GUI에서 확인 필요)**
4. **로봇 주행·협동 운반 시 차체·범퍼 덜컹거림("덜컹덜컹") 해결:**
   - 사용자 지시 원문: *"들고 갈 때 범퍼가 너무 덜컹덜컹거려. 로봇 자체가 이동하는 과정에서 덜컹덜컹 거리는 거 같은데 USD가 문제인건가?"*
   - 원인 규명 및 세션 레이어 물리 보정(`condition_mecanum_base_60hz`)을 반영해 두었으며(아래 4장 상세), 집 PC GUI에서 실제 29 m 운반 안정성을 최종 확인하면 된다.

---

## 2. 브랜치 커밋 이력 및 주요 변경 파일 맵

- 기준 브랜치: `origin/main` (`4b41b967e5ebd308a664becc5f344fdb48059f30`)
- 작업 브랜치: `integration/60hz-unified-manipulation`

| 순서 | 커밋 / 영역 | 핵심 변경 내용 | 주요 파일 |
|---|---|---|---|
| 1 | `969ccfe` 중앙 모션·패드 설정 구축 | 60 Hz 공통 팔·메카넘·흡착·작업자 트레이 파라미터를 `motion.yaml`로 단일화하고 2 mm `flat` 패드 캡(`124.5 mm` 개구) 전 로봇 통일 | `repair_common/config/manipulation/motion.yaml`, `isaacpjt/repair_shop/shop_config.py`, `isaacpjt/repair_shop/arm_motion.py`, `isaacpjt/repair_shop/sim_config.yaml` |
| 2 | `e2156a5` 범퍼 3열 통일 & 스캔 좌표 복원 | 구형 `RearBumper` 3열 비활성화 → 3열 모두 `Front_Bumper`+운반 손잡이+전용 거치대로 통일, `coop_stage_*` `y=0.90` 복원, 맨 앞줄 깊이 우선 선택, 맵 재생성 | `isaacpjt/repair_shop/unified_env.py`, `isaacpjt/repair_shop/sim_config.yaml`, `repair_common/config/locations.yaml`, `isaacpjt/repair_shop/coop/seg_bumper_infer.py`, `repair_common/maps/shop*.pgm` |
| 3 | `e73b6a3` PR #114 작업자 트레이 깊이 스캔 연동 | 빈 손 상태에서 45° 사선 깊이 스캔(`oblique_goal` + 점유 격자 + `plan_slot`) 후 빈자리에 진열물품 안착, `slot_provider` 오버라이드 유지 | `isaacpjt/repair_shop/arm_skills/worker_tray.py`, `isaacpjt/repair_shop/retail_grasp/retail_place.py`, `isaacpjt/repair_shop/retail_grasp/retail_pick_test.py` |
| 4 | `d6651cd` PR #111 공구상자 반환 선별 이식 | `suppress_cross_class(0.06 m)`, 다중 가중치 스캔, 손목 `>270°` 되감기, `--return-to-shelf` 정리/반납 시퀀스 및 60 Hz 평면 패드 파지 보정 | `isaacpjt/repair_shop/toolbox_grasp/scan_inference.py`, `toolbox_grasp_sequence.py`, `toolbox_unload_prelude.py`, `toolbox_regrasp_prelude.py` |
| 5 | `01ec416` 흡착 로봇(`robot3`) 60 Hz & V2 보정 | `suction_multibox.py` 강제 `1/240` 제거, `motion.yaml` 속도 연동, V2 `Tray1` `(0.9, 2.1, 2.2, 3.0)` 및 복도 `CORRIDOR_Y = -2.80` 갱신, `skills.yaml` 캘리브레이션 등록 | `isaacpjt/repair_shop/suction/suction_multibox.py`, `suction/multi_box_plan.py`, `isaacpjt/repair_shop/arm_skills/suction_transfer.py`, `repair_common/config/manipulation/skills.yaml` |
| 6 | `86ad640` PR #132(60 Hz) 병합 & 물리 시간 보정 | `origin/fix/shared-simulation-frequency`(`075a143`) 병합, 60 Hz 메카넘 정지마찰 데드존 최소 속도 바닥값, 프레임 대기 시간 스케일링, 선반 립 오검출 필터 | `isaacpjt/repair_shop/coop/leader_follower_ctrl.py`, `isaacpjt/repair_shop/retail_grasp/retail_scan.py` 외 |
| 7 | 최신 커밋: GUI 응답없음·휘청임 제거 + Gate 1~3 완결 + Gate 4 60 Hz 드라이브/롤러/무동작 개선 | 비전/IK 중 `world.render()` 펌핑, 복셀 충돌 모델 30배 가속, 연속 $C^2$ 폴리라인, `bulb_box` 처짐 보정, `near` 줄 시선 벡터 및 카메라 높이 보정, 흡착 `WORKER_TRAY_COLUMNS=(1.68, 1.96, 1.38)`, 협동 Nav2 제외(`use_nav2: false`), 60 Hz 팔 관절 드라이브 게인(`OFFICIAL_ARM_DRIVES_60HZ`), 60 Hz 메카넘 롤러/차축 진동 보정(`condition_mecanum_base_60hz`), 협동 파지 전 팔 동작 단순화 | `isaacpjt/repair_shop/unified_env.py`, `coop_task_runner.py`, `arm_motion.py`, `retail_grasp/*`, `toolbox_grasp/toolbox_grasp_sequence.py`, `suction/*`, `repair_common/config/manipulation/motion.yaml`, `repair_common/config/cooperative_policy.yaml`, `robotics/repair_manipulator/.../cooperative_bridge_server.py` |

---

## 3. 현재까지 완료된 검증 현황 (GPU 노트북 RTX 5080 · 60 Hz 실시간 `--gui` 기준)

| 게이트 | 검증 항목 | 상태 | 실측 결과 요약 |
|---|---|---|---|
| **Gate 0** | 정적 레이아웃 · 단위 테스트 · 문법 검증 | **PASS** | `pytest` 40 passed (`test_retail_plan`, `test_scan_geometry`, `suction/tests`, `test_v2_runtime_contract`), `check_shop.py` 통과, `git diff --check` 통과 |
| **Gate 1-A** | 진열 3종 뒷줄(`--row far`) + PR #114 트레이 장애물 회피 (`--gui`) | **3/3 PASS** | • `washer_fluid --row far --preoccupy-tray front`: 트레이 앞쪽 기존 `toolbox_A`(`881 cells`) 깊이 감지 후 빈자리 `[1.772, 2.275, 0.450]` 직립 안착, 충돌 0<br>• `engine_oil --row far`: `[1.513, 2.359, 0.450]` 직립 안착, 충돌 0<br>• `bulb_box --row far`: `180°` 평행축 파지 → `[1.500, 2.361, 0.500]` 기울기 `0.0°` 안착, 충돌 0 |
| **Gate 1-B** | 진열 3종 앞줄(`--row near`) (`--gui`) | **3/3 PASS** | • `engine_oil --row near`: `[1.500, 2.358, 0.450]`, 충돌 0<br>• `washer_fluid --row near`: `[1.504, 2.357, 0.450]`, 충돌 0<br>• `bulb_box --row near`: `[1.499, 2.363, 0.500]` 기울기 `0.0°`, 충돌 0<br>*(전 구간 "응답 없음" 0회, 팔 뻗기 차체 휘청임 0회)* |
| **Gate 2** | 공구상자 공급 & PR #111 정리/반납 (`--gui`) | **2/2 PASS** | • 공급(`--item toolbox_A --current-scene --waypoint-scan --attempt-pick`): `xy오차 0.005 m`, `기울기 0.0°`, `yaw오차 1.4°`<br>• 반납(`--return-to-shelf`): 사선 다중 가중치 스캔 `toolbox_A(0.97)`·`toolbox_B(0.96)` 검출(교차 클래스 중복 억제), 후방 포켓 2개 적재 → 공구대 하역 `xy오차 0.005 m / 0.011 m`, `기울기 0.0°` |
| **Gate 3** | 흡착 로봇(`robot3`) PR #79 다중 박스 CV 적재·운반·하역 (`--gui`) | **PASS** | `suction_multibox.py --large 1 --small 1`: `physics_dt=0.01667(60 Hz)`, `StockBox_1_1_1_L(5 kg)` + `StockBox_1_1_4_S(1 kg)` `completed_batches=[["L","S"]]`, `Tray1` 안착 `tilt_deg: 0.0°`, `status_not_closed_ticks: 0`, `max_slip_m: 0.0099`, `final_tray_empty: true` |
| **Gate 4** | 2대 협동 범퍼 운반 (`robot1 + robot2`, Nav2 제외 순수 메카넘 `start` 모드, `--gui`) | **90% 완료 → 최종 주행/안착 확인 필요** | • 충전소 출발 → 집결 → 3열 중 맨 앞줄(`y=3.10`) seg13 AI 포착(`conf=0.951`) → 양쪽 손잡이 ArUco 인식(`목 위치 오차 1.3~1.6 mm`) → 60 Hz 드라이브 게인 보정 후 수직 진입(`오차 L=1.4 mm, F=0.9 mm`) → `+181 mm` 부양(`z=0.634 m`)까지 GUI 통과<br>• 직후 발견된 ① 주행 덜컹거림(`condition_mecanum_base_60hz`), ② 과예압(`0.675 → 0.648 rad`), ③ 파지 전 불필요한 팔 왕복/순차 대기 제거를 코드에 반영 완료 → **집 PC에서 전체 29 m 운반·안착·복귀 GUI 1회 검증 필요** |

---

## 4. Gate 4(협동 범퍼 운반)에서 규명한 핵심 물리 원인과 반영된 코드 설명

집 데스크톱 AI가 중복 조사 없이 바로 핵심을 파악할 수 있도록 GPU 노트북에서 실측으로 밝혀낸 물리 원인 3가지를 기록합니다.

1. **원인 1 — 60 Hz에서 팔꿈치·손목 1번 관절 역방향 튕김 (`OFFICIAL_ARM_DRIVES_60HZ`로 해결 완료):**
   - 기존 `unified_env.py`의 `OFFICIAL_ARM_DRIVES`는 240 Hz 기준으로 팔꿈치(`stiffness = 471,095 N·m/deg`)와 `ur_wrist_1_joint`(`stiffness = 182,619 N·m/deg, damping = 6.087`, 감쇠비 $\zeta \approx 0.005$)가 과도하게 높게 잡혀 있었습니다.
   - `dt = 1/60 s`에서는 `maxForce = 56 N·m` 포화 토크가 스텝마다 부호를 바꾸는 bang-bang 발진을 일으켜, 하강 중 `wrist_1`이 반대 방향으로 `25°` 튕기면서 손잡이 옆면을 치고 오차(`76~139 mm`)가 났습니다.
   - `unified_env.py`에 `OFFICIAL_ARM_DRIVES_60HZ`(`elbow: 29,443 / damp 40`, `wrist_1: 11,414 / damp 18` 등)를 추가해 `physics_hz <= 90`일 때 자동 적용한 결과, **손잡이 진입 오차가 `L = 1.4 mm, F = 0.9 mm`로 즉시 수렴**했습니다.

2. **원인 2 — 로봇 차체 주행 덜컹거림 ("덜컹덜컹") (`condition_mecanum_base_60hz` 반영 완료):**
   - 장면 USD(`environment_setting_robot1_nav_05_..._front_arm_spawn.usda`)를 분석한 결과, 약 **200 kg**인 Ridgeback 로봇이 원통 바퀴가 아니라 **바퀴당 12개씩 총 48개의 `0.07 kg(70 g)`짜리 16각 다각형(`convexHull`) 메쉬 롤러**(`diagonalInertia = 1.0e-5`, 본체 대비 관성비 **710,000 : 1**, `contactOffset = 2 mm`) 위에 얹혀 있고, 앞차축 `front_rocker` 관절이 `±5°`(`damping = 20`)로 풀려 있습니다. 또한 각 롤러의 장축 반경이 `0.024 m` 타원체라 인접 롤러 사이(`15°` 경계)마다 반지름이 `75.90 mm → 74.15 mm`로 줄어드는 `1.75 mm` 기하학적 골짜기가 1바퀴당 12개 존재합니다.
   - `unified_env.py`의 `condition_mecanum_base_60hz()`에서 원본 USD 파일을 건드리지 않고 세션 레이어로 ① 롤러 유효 질량(`0.55 kg`)·관성(`6e-4, 8e-4, 8e-4`) 보정, ② 롤러 `contactOffset = 0.012 m` 확대, ③ `front_rocker` 유격 잠금(`±0.05°`, `k=5000, d=500`), ④ `chassis_link` TGS 솔버 반복 수(`pos=64, vel=8`) 상향을 적용했습니다.
   - 단독 주행 벤치마크 실측 결과 **수직 충격 최대 속도(`vz_max`)가 `186.9 mm/s → 92.6 mm/s`(50% 감소), 상하 진폭(`z_p2p`)이 `4.49 mm → 2.59 mm`로 절반 이하로 감소**했습니다.

3. **원인 3 — 2 mm 평면 패드에서의 손잡이 예압(`grasp_close`) 과압착 조정:**
   - 직전 GUI 시험에서 2 mm 평면 패드용 `search_cap = 0.655, hold_cap = 0.675 rad`를 줬을 때 `35 mm` 손잡이 핀을 `pad_center_gap = 28.0 mm`(실효 내측 간격 `24 mm`)까지 과압착한 상태에서 주행 진동이 겹치며 `transport_corridor_1`(`sim = 56.3 s`)에서 범퍼가 미끄러졌습니다.
   - 이전 부양 성공 시험(`L_stall = 0.6195 rad`에서 `pad_center_gap = 33.9 mm` 밀착 확인) 데이터에 맞춰 `coop_task_runner.py`의 평면 패드 기준을 **`search_cap = 0.625, hold_cap = 0.648 rad`**로 조정해 두었습니다.

---

## 5. 집 데스크톱 AI가 이어서 수행할 남은 작업 (Gate 4 마무리 순서)

### Step 1. 환경 및 가중치 경로 확인
집 데스크톱 워크스페이스에서 브랜치를 체크아웃하고 최신 상태를 확인합니다.

```bash
git fetch origin
git checkout integration/60hz-unified-manipulation
git status
```

비전 추론용 Python 가상환경(ultralytics + opencv 포함)과 가중치 3종 경로를 집 데스크톱 경로에 맞게 환경변수로 확인·지정합니다:
- `COBOT3_SEG13_PYTHON` (예: `~/3rd_project_ws/envs/seg13/bin/python` 또는 집 PC의 ultralytics venv python)
- 진열 3종 가중치: `REPAIR_RETAIL_WEIGHTS` (파일명 `retail_3cls_seg_v2_best.pt`)
- 공구상자 A/B 가중치: `REPAIR_TOOLBOX_WEIGHTS` (파일명 `toolbox_AB_seg_v2_best.pt`)
- 범퍼 seg13 가중치: `COBOT3_SEG13_WEIGHTS` (또는 `isaacpjt/repair_shop/coop/seg_bumper_infer.py`의 기본 탐색 경로 확인)

### Step 2. Gate 4 — 2대 협동 범퍼 운반 60 Hz 실시간 GUI 검증 실행 (Nav2 제외 순수 메카넘 `start` 모드)
저장소에 이미 내장된 공식 단독 검증 도구 `tools/integration/coop_direct_check.py --gui`를 실행합니다(내부에서 `run_sim.py --play-on-start --robots robot1,robot2`를 GUI로 띄우고 `/coop_cmd`에 `c1 start t1 robot1 robot2 bumper_pickup lift_1_tray charge_A charge_B`를 발행함):

```bash
# Isaac Sim 폴더 경로(집 PC 경로에 맞게 ISAAC_DIR 지정)
export ISAAC_DIR=~/isaacsim
export COBOT3_SEG13_PYTHON=<집_PC_비전_venv_python_경로>

python3 tools/integration/coop_direct_check.py \
  --gui \
  --isaac "$ISAAC_DIR" \
  --receiving lift_1_tray \
  --out /tmp/g4_60hz_coop_final
```

**합격 확인 기준 (`/tmp/g4_60hz_coop_final/result.json` 및 `coop_diag.json`):**
1. `physics_hz = 60`, `rendering_hz = 60` 유지 및 창 "응답 없음" 없음.
2. 범퍼 3열(`y = 3.10, 4.30, 5.50`) 모두 통일된 손잡이 부착 `Front_Bumper` + 전용 거치대로 표시되고, 맨 앞줄(`y = 3.10`)을 정확히 스캔·파지함.
3. 파지 전 팔 동작이 깔끔한지 확인:
   - 1차 마커 인식에서 마커가 중앙 부근이면 불필요한 2차 상하 왕복 없이 곧바로 `pregrasp`로 가고,
   - `pregrasp` 후 **양팔이 동시에 수직 하강**해 잡는지 확인 (`slide_end` 오차 `< 10 mm`).
4. 29 m 운반(`transport_retreat` → `transport_corridor_1..4` → `transport_maneuver` → `transport_dock`) 동안 낙하 없이 수령 거치대 `lift_1_tray`(`[4.30, 2.60]`)에 안착(`place_check.ok == true`: 수평 `< 100 mm`, 높이 `< 30 mm`, 기울기 `< 5°`)하고 퇴각·충전소 복귀 완료(`status == PASS` / `c1 ok 1 1 1 0 ...`).

### Step 3. (만약 Gate 4 운반 중 잔여 진동이나 범퍼 숙임/미끄럼이 생길 경우) 즉시 적용할 튜닝 가이드
만약 29 m 운반 도중 `_check_drop`(`z < z_top - 0.05 m`)이나 피치 숙임이 아직 발생한다면 이미 원인이 좁혀져 있으므로 아래 순서대로 즉시 보정할 수 있습니다:

1. **운반 중 그립 축 둘레 피치 수평 보정기 활성화 (`isaacpjt/repair_shop/sim_config.yaml` 156행):**
   - 현재 `bumper_transport.control.level_gain: 0.0`으로 꺼져 있습니다. 이를 **`level_gain: 0.6`**으로 켜면 주행 잔여 진동으로 범퍼가 서서히 숙여질 때 양쪽 손목이 실시간으로 `0°` 수평을 복원합니다.
2. **운반 주행 속도 및 가감속 완충 (`sim_config.yaml` 143·153·155행):**
   - 60 Hz에서 메카넘 롤러 경계 충격을 더 줄이려면 `gather_v_mps: 1.15 → 0.75`, `carry_v_mps: 0.34 → 0.28`, `ramp_s: 1.5 → 1.8`로 부드럽게 낮춥니다.
3. **손잡이 핀 마찰력 및 예압 미세 조정 (`unified_env.py` 536행 & `coop_task_runner.py` 1825행):**
   - `unified_env.py` `attach_bumper_transport_handles`의 `/World/items/handle_physics_material` 마찰계수(`StaticFriction 1.0 → 2.5`, `DynamicFriction 0.9 → 2.2`)를 고무 패드(`pad_mu: 3.0`)와 맞추고, `coop_diag.json`의 `stall` 로그에서 `pad_center_gap_m`(`≈ 0.032~0.034 m`가 이상적)을 확인해 `hold_cap`(`0.645~0.658 rad`)을 미세 조정합니다.

### Step 4. 최종 회귀 스모크 확인 및 PR 마무리
`unified_env.py`에 추가된 `OFFICIAL_ARM_DRIVES_60HZ`와 `condition_mecanum_base_60hz`는 4대 로봇 공통으로 적용되므로, Gate 4 통과 후 아래 대표 스모크를 빠르게 돌려 기존 Gate 1~3 통과 결과에 회귀가 없는지 확인합니다:

```bash
# 1) Gate 0 정적/단위 테스트
PYTHONPATH=repair_common:isaacpjt/repair_shop pytest -q \
  isaacpjt/repair_shop/retail_grasp/test_retail_plan.py \
  isaacpjt/repair_shop/toolbox_grasp/test_scan_geometry.py \
  isaacpjt/repair_shop/suction/tests/ \
  repair_common/test/test_v2_runtime_contract.py

# 2) Gate 1 대표 1건 (전구박스 + 작업자 트레이 장애물 회피, 60 Hz GUI)
"$ISAAC_DIR/python.sh" isaacpjt/repair_shop/retail_grasp/retail_pick_test.py \
  --item bulb_box --level 1 --row far --preoccupy-tray front \
  --weights "$REPAIR_RETAIL_WEIGHTS" --vision-python "$COBOT3_SEG13_PYTHON" \
  --gui --shot-camera --out /tmp/smoke_g1_bulb

# 3) Gate 2 대표 1건 (공구상자 반납, 60 Hz GUI)
"$ISAAC_DIR/python.sh" isaacpjt/repair_shop/toolbox_grasp/toolbox_grasp_sequence.py \
  --return-to-shelf --weights "$REPAIR_TOOLBOX_WEIGHTS" --vision-python "$COBOT3_SEG13_PYTHON" \
  --gui --out /tmp/smoke_g2_return

# 4) Gate 3 대표 1건 (흡착 다중 박스, 60 Hz GUI)
"$ISAAC_DIR/python.sh" isaacpjt/repair_shop/suction/suction_multibox.py \
  --large 1 --small 1 --gui --out /tmp/smoke_g3_suction
```

모두 이상 없으면:
1. 변경 사항을 깔끔하게 커밋·푸시하고(`git diff --check` 및 불필요한 임시 파일·가중치 미포함 확인),
2. PR 제목에서 `[병합금지][WIP]`를 제거하고 `gh pr ready`로 전환한 뒤 PR 본문의 Gate 4 결과 칸을 최종 실측 수치로 업데이트해 사용자에게 보고합니다. (**사용자가 확인하기 전까지 `main`에 직접 merge 하지 마십시오.**)
