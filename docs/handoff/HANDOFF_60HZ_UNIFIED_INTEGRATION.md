## 개요

최신 `origin/main`(`4b41b96` — PR #133 ← PR #131 진열물품 3종 v5 병합본)을 기준으로 미연결 조작 PR(**PR #114** 작업자 트레이 깊이 스캔 배치 · **PR #111** 공구상자 정리/반환), **PR #79** 흡착 다중 박스 CV 파이프라인, **2대 협동 범퍼 운반**(범퍼 3열 에셋 통일 · 스캔 좌표 복원 · 1차 시연 직접 메카넘 구동), 그리고 **PR #132 공통 60 Hz 물리/렌더링 주기**를 통합·검증하고, 각 파일에 분산되어 있던 로봇팔·주행 속도 및 그리퍼/조작 설정을 `repair_common/config/manipulation/motion.yaml` 한곳에서 중앙 관리하도록 정리했습니다.

- **제외 및 보호 범위 준수:** 구현 전 상태인 **PR #123**(`feat-122-retail-tray-demo`)은 일절 수정하지 않았으며, 다른 팀원의 **PR #116** 잠정 주행 좌표(`tool_rack`, `lift_1_wait`, `bumper_rack_park_1`, `refuge_*`)도 원본 그대로 유지했습니다.
- 상세 설계·원인 분석·재현 명령은 `docs/handoff/HANDOFF_60HZ_UNIFIED_INTEGRATION.md`에도 함께 정리되어 있습니다.

---

## 핵심 변경 사항

### 1. 로봇팔·주행 속도 및 조작 파라미터 중앙 집중화 (`repair_common/config/manipulation/motion.yaml`)
- **60 Hz 1:1 실시간 기준 팔 속도 프로파일 단일화:**
  - `empty_cart_speed_mps: 0.26`, `carry_cart_speed_mps: 0.15`, `touchdown_cart_speed_mps: 0.07`, `ang_speed_rad_s: 0.75`, `empty_joint_speed_rad_s: 0.72`, `carry_joint_speed_rad_s: 0.38`, `orbit_joint_speed_rad_s: 0.65` (+ 전역 `speed_scale: 1.0`).
  - 선반 진입·하강 구간에 연속 $C^2$ 5차 다항식(`run_joint_polyline`)을 적용하고, 비전 추론(`subprocess.Popen`) 및 다중 시드 IK/충돌 탐색 중 `world.render()`를 펌핑(+ 4.5 mm 복셀 중복 제거로 충돌 검사 30배 가속)하여 **GUI "응답 없음" 프리징과 차체 반동·휘청거림을 완전히 제거**했습니다.
- **2F-140 2 mm 평면 패드 캡 전 로봇 통일 (`gripper_2f140`):**
  - `pad_cap: flat`, `cap_layer_m: 0.002`, `cap_taper_m: 0.0` (순개구 `124.5 mm`)으로 투핑거 그리퍼 로봇(`robot1`, `robot2`)을 통일하여 100 mm `bulb_box`, 110 mm `toolbox_A/B`, 35 mm 범퍼 운반 손잡이를 단일 패드 사양으로 모두 안정 파지합니다.
- **60 Hz 팔 관절 드라이브 & 메카넘 베이스 롤러/앞차축 물리 보정 (`unified_env.py` 세션 레이어):**
  - `OFFICIAL_ARM_DRIVES_60HZ`: 240 Hz 기준 과강성·저감쇠(`elbow 471k / wrist_1 182k, ζ≈0.005`)가 60 Hz(`dt=1/60 s`)에서 일으키던 `maxForce(56 N·m)` 포화 진동과 역방향 손목 튕김을 해소했습니다 (`slide_end` 진입 오차 `95~121 mm → 0.5~0.7 mm`).
  - `condition_mecanum_base_60hz`: 원본 USD 파일을 직접 수정하지 않고 런타임 세션 레이어에서 48개 경량(`70 g`) 다각형 메카넘 롤러의 유효 질량·관성비 보정, `contactOffset` 확대(`2 mm → 12 mm`), `front_rocker` 유격 잠금(`±0.05°`), TGS 솔버 반복 수(`pos=64, vel=4`) 상향을 적용하여 **60 Hz 주행 차체 상하 덜컹거림을 절반 이하(`vz_max 186.9 → 92.6 mm/s`, 협동 운반 실측 `base_z_std = 0.56 mm`)로 억제**했습니다.

### 2. 진열물품 3종 v5 유지 + PR #114 작업자 트레이 깊이 스캔 연동 (`retail_grasp/` · `worker_tray.py`)
- PR #131 → #133 기준선(2층 단일 선반 `Shelf1 z=0.860 m`, 100 mm `bulb_box` 평행축 파지, `carry_drop: false` 직공전, 로봇 쪽 가장자리 `near_edge_inset_m: 0.16` 바닥 접촉 감지 밀착 릴리스)을 유지하면서, `far` 줄 0.81 m 도달 시 처짐 보정(`grasp_top_margin_by_item: {bulb_box: -0.020}`)과 `near` 줄 근접 스캔 시선 벡터(`base_xy` 전달)·카메라 높이(`0.95~1.06 m`)를 보정했습니다.
- **PR #114 연동:** 빈 손 상태에서 45° 사선 깊이 스캔(`oblique_goal` + 점유 격자 + `plan_slot`, `ITEM_GAP_M = 0.05 m`)으로 기존 물체를 회피해 빈자리에 안착하며, 외부 `slot_provider` 주입 훅도 그대로 유지합니다(베이스 전진 주행은 기본 OFF).

### 3. PR #111 공구상자 정리/반환 선별 이식 (`toolbox_grasp/`)
- 구형 장면 USD 없이 다중 가중치 스캔(`scan_inference.py`), 타 클래스 중복 억제(`suppress_cross_class(radius_m=0.06)`), 손목 `|q| > 270°` 되감기, `toolbox_unload_prelude.py`, `toolbox_regrasp_prelude.py`, `--return-to-shelf` 시퀀스를 V2 `main`에 이식했습니다.

### 4. 흡착 로봇(`robot3`, PR #79 `suction_multibox.py`) 60 Hz 통합 및 V2 좌표 정합 (`suction/`)
- `suction_multibox.py`의 강제 `1/240` 주기 덮어쓰기를 제거해 공통 60 Hz에서 동작하도록 맞추고, `motion.yaml` 흡착 속도(`speed_scale: 1.35`, `contact_speed_scale: 1.2`), `PHYS_DT` 기준 렌더/관측 대기 프레임, V2 `Tray1` 경계 `(0.9, 2.1, 2.2, 3.0)`, `WORKER_TRAY_COLUMNS = (1.68, 1.96, 1.38)`, 복도 `CORRIDOR_Y = -2.80` 및 `skills.yaml` `suction_transfers.robot3`를 반영했습니다.

### 5. 범퍼 3열 에셋 통일 · 스캔 좌표 복원 · 1차 시연 순수 메카넘 협동 운반 정리 (`coop_task_runner.py` · `unified_env.py` · `cooperative_bridge_server.py`)
- 구형 손잡이 없는 `RearBumper` 3열을 모두 비활성화하고 **3열(`y = 3.10, 4.30, 5.50`) 모두 `Front_Bumper` + 탈부착 운반 손잡이 + 전용 안장 거치대**로 통일 조립했으며, `coop_stage_leader/follower`를 `y = 0.90` 정면 스캔 대기 좌표로 복원하고 `shop.pgm` / `shop_collision.pgm`을 갱신했습니다.
- 1차 시연 기준에 맞춰 협동 운반에서 Nav2를 제외(`cooperative_policy.yaml` `use_nav2: false`, `cooperative_bridge_server.py` 기본 `start` 모드)하여 집결·폐쇄사슬 운반·복귀 전 구간을 직접 메카넘 제어로 수행합니다.
- 파지 전 불필요한 팔 동작(1차 마커 중앙 포착 시 2차 `+30 cm` 상하 왕복 생략, 양팔 동시 수직 하강 진입)을 단순화했습니다.

---

## 60 Hz GPU 실시간 GUI 검증 결과 (RTX 5080 Laptop · `physics_hz=60, rendering_hz=60`)

| 게이트 | 검증 시나리오 (`--gui`) | 판정 | 실측 지표 |
|---|---|---|---|
| **Gate 0** | `tools/layout/check_shop.py` · 단위 테스트 40건 · `git diff --check` | **PASS** | `shop.pgm` / `shop_collision.pgm` 불일치 `0칸`, `pytest` `40 passed`, 문법/공백 오류 `0` |
| **Gate 1-A** | 진열 3종 뒷줄(`--row far`) + PR #114 작업자 트레이 장애물 회피 | **3/3 PASS** | • `washer_fluid --preoccupy-tray front`: 앞쪽 `toolbox_A`(`881 cells`) 감지 후 `[1.772, 2.275, 0.450]` 직립 안착<br>• `engine_oil`: `[1.513, 2.359, 0.450]` 직립 안착<br>• `bulb_box` (+ 최종 회귀 스모크 재검증): `180°` 평행축 파지 → 직립 안착(`tilt 0.0°`), 충돌 `0` |
| **Gate 1-B** | 진열 3종 앞줄(`--row near`) | **3/3 PASS** | `engine_oil` `[1.500, 2.358, 0.450]` · `washer_fluid` `[1.504, 2.357, 0.450]` · `bulb_box` `[1.499, 2.363, 0.500]` (`tilt 0.0°`, 전 구간 응답없음 `0회`, 휘청임 `0회`) |
| **Gate 2** | 공구상자 공급 & PR #111 정리/반납(`--return-to-shelf`) (+ 최종 회귀 스모크 재검증) | **2/2 PASS** | • 공급(`toolbox_A`): `xy오차 0.005 m`, `기울기 0.0°`, `yaw오차 1.4°`<br>• 반납(`--return-to-shelf`): `toolbox_A(0.97)`·`toolbox_B(0.96)` 사선 검출(타 클래스 억제) → 후방 포켓 적재 → 공구대 반환 `xy오차 0.005 / 0.011 m`, `기울기 0.0°` |
| **Gate 3** | 흡착 로봇(`robot3`) PR #79 다중 박스(`suction_multibox.py --large 1 --small 1`) (+ 최종 회귀 스모크 재검증) | **PASS** | `StockBox_1_1_1_L(5 kg)` + `StockBox_1_1_4_S(1 kg)` `completed_batches=[["L","S"]]`, `Tray1` 연속 호 하역 `tilt_deg: 0.0°`, `status_not_closed_ticks: 0`, `final_tray_empty: true` |
| **Gate 4** | 2대 협동 범퍼 운반(`robot1 + robot2`, 3열 통일 장면, 순수 메카넘 `start` 모드 29 m E2E) | **PASS** | 맨 앞줄(`y=3.10`) AI 분할 `conf=0.957` → 1회 마커 인식(`목 오차 1.2/1.2 mm`) → 양팔 동시 진입(`오차 0.7/0.5 mm`) → 29 m 운반(`base_z_std=0.56 mm`, `pitch -3.9°~+2.5°`) → `lift_1_tray` 안착 **`dxy=9.2 mm, dz=0.4 mm, tilt=0.0°`** → 손 빼기(`380 mm, IK 실패 0`) → 충전소 복귀 완료 |
