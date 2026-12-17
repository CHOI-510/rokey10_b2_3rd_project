# 진열서랍 품목(워셔액 · 엔진오일 · 전구박스) 파지 → 작업자 트레이 — 단독 시험

진열대(`/World/PartsRack`) 정면 웨이포인트에서 카메라로 스캔 → 요청 품목 검출 → **Nav2 없이** 메카넘 주행으로 그 품목과 같은 축까지 접근 →
손으로 파지 → 로봇 트레이 `spare` 홈에 적재 → **트레이 안 품목을 CV 로 다시 잡아** 작업자 트레이(`/World/Tray1|2`)에 올려둔다.

> 상태: **단독 시험 단계** (관제/통합은 하지 않음). 대상은 **2층 단일 선반(`Shelf1`, index 1)의 엔진오일 · 워셔액 · 100 mm 전구박스 3종**.
> 2 mm 평면 패드 캡(`pad_cap: flat`, 순개구 124.5 mm)과 100 mm 전구박스로 3종 모두 실제 GUI 검증을 통과했다 (`experiments/retail_display_grasp_v5/report.md`).

## Isaac Sim 에서 시험

```bash
cd <repo>
ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim \
isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_oil --item engine_oil --level 1 --no-close-scan
# --level 은 층 index(0=1층, 1=2층, 2=3층). 빼면 앞줄이 비어 있는 품목 중 신뢰도 최고를 자동 선택.
# 화면으로 보려면 --gui. 파지까지만 보려면 --no-place. 스캔만 보려면 --scan-only.
```

주요 옵션: `--item {engine_oil,washer_fluid,bulb_box}` · `--level` · `--row {near,far}`(층과 함께 사용, `far` 는 같은 층의 로봇 쪽 가까운 줄 품목 prim 비활성화) · `--workplace`(기본 `lift_1`) · `--min-front-gap`(테스트용 진열대 앞면 여유 하한 override) · `--scan-waypoint X Y YAW` · `--scan-pose TILT CAMH FWD` · `--standoff` · `--no-place` · `--scan-only` · `--shot-camera`(GUI 추적 카메라) · `--vision-weights`.
가중치 기본값 `~/Downloads/shop_sets_weights_v2/retail_3cls_seg_v2_best.pt` (git 에 없음, 커밋 금지). 결과: `--out` 의 `hook_log.txt` · `result.json` · RGB/깊이 · 검출.
판정은 로그의 `RESULT: PASS/FAIL` 줄 (종료 코드는 항상 0 — 아래 한계).
순수 계산 단위시험: `python -m unittest test_retail_plan` (이 폴더에서, 16건).

## 인식 · 선택 규칙

- 층: `retail_config.yaml` `rack.levels: [1]` (2층 단일 선반 `Shelf1`). 1·3·4층 판과 품목은 장면에서 제거했다.
- 뒷줄 규칙: 같은 층 · 같은 열에서 **로봇 쪽(앞줄)에 다른 품목이 있으면 뒷줄 품목은 고르지 않는다**. 앞줄이 비어 있으면 뒷줄을 잡는다 (`blocked_by_front`, `choose_detection`).
  - `--row far --item <품목> --level <층>` 시험 도구는 정적 점유 때문에 가려진 안쪽 줄을 보기 위해 같은 층의 가까운 줄 `*_Rear` 품목 prim 을 세션 레이어에서 비활성화한다. 이는 **시험 전용 장면 조작**이며 관제 동작이 아니다.
  - 작업자 트레이 목적지는 `locations.yaml` 의 `workplaces.<workplace>.tray` → `locations.<이름>` 정차 위치와 `retail_config.yaml` 의 `worker_tray.tray_prim_by_workplace.<workplace>` prim 을 명시적으로 대응시킨다. `Tray1/Tray2` 위치로 자동 선택하지 않는다.
- 스캔 자세: 카메라를 수평(`tilt_deg 0`)으로 두고 높이 1.05 m · 전방 0.30 m. 1~3층이 화면 가운데에 오고 바닥은 거의 안 보인다 (모서리 4개 모두 640×480 안).
- 접근 거리: 층별 `approach.standoff_by_level` (1·2층 1.0 m, 3층 0.9 m). 차체 앞면 ↔ 진열대 앞 가장자리 여유 약 0.46 m / 0.36 m (이전 0.26 m 는 너무 가까웠음).

## 스캔 웨이포인트 교체 (Nav2 담당 확정 후)

`retail_config.yaml` 의 `scan_location` (`locations.yaml` 의 `retail_shelf_scan`)을 참조한다. 시험에서는 `--scan-waypoint X Y YAW` 로 덮어쓴다.
현재 값 `(12.3, -5.9, -π/2)` 는 **임시**. 검증은 코드가 한다 — 사용 층 모서리가 화면 밖이면 `rack_not_fully_visible_from_scan_waypoint` 로 실패한다.

## 통합 담당자용

- `retail_runtime.RetailPick(ToolboxPick)` — 공구상자와 같은 패턴. 비전 노드가 품목 `cv_pose = (x, y, z윗면, yaw)` (차체 기준)를 주면 `RetailPick(cid, 'pick', 'retail', motion, rcfg, cfg, held, cv_pose=..., world=..., camera=None)` 로 만든다. 끝나면 `held = {item, item_rb, item_id, in_base_tray=True, approach='top'}`.
- `retail_place.RetailTrayPlace(RetailPick)` — spare 홈의 품목을 **CV 로 다시 잡아** 작업자 트레이에 놓는다. `arm_link.py` 는 수정하지 않았다.
  - 관측 계약: 과제가 `obs_request` 를 세우면 드라이버(시험 코드 / 향후 ROS 비전 노드)가 깊이로 `retail_plan.fit_tray_item` 을 돌려 `obs_result = {center_xy, yaw_long, top_z}` 를 채운다.
  - 작업자 트레이 prim 은 `RetailTrayPlace(..., tray_prim='/World/Tray1/Top')` 으로 명시한다. 시험 스크립트는 `workplaces.<workplace>.tray` 정차 위치와 `worker_tray.tray_prim_by_workplace` 설정으로 이 값을 정한다.
  - **PR #114 적용 지점**: `slot_provider(tray_box) -> (x, y)` 훅. 기본은 `retail_config.yaml` 의 `worker_tray.slot_offsets_left_m` 로 정한 고정 슬롯. #114 병합 후 그 트레이 스캔 · 빈 슬롯 선택 함수를 이 훅에 연결하면 된다.
- 비전: `retail_inference.py` (ultralytics 별도 파이썬), 클래스 `bulb_box · engine_oil · washer_fluid`.
- 설정: `retail_config.yaml`. 자산 크기는 `repair_common/config/assets.yaml` 에서 읽는다 (여기에 중복 정의하지 않음).
- 파일: `retail_plan.py`(순수 계산) · `retail_scan.py`(스캔/투영) · `retail_collision.py`(팔 메시 ↔ 진열대 구조물 간격) · `retail_runtime.py`(파지) · `retail_place.py`(트레이 재파지 · 작업자 트레이) · `retail_pick_test.py`(단독 시험).

## 동작 설계 (요약)

1. 스캔 → 검출 → 마스크 깊이점으로 윗면 직사각형 맞춤 (GT 중심 오차 수 mm, yaw ≈1°).
2. 선택 품목과 **같은 x 축**으로 메카넘 접근 (공구상자와 같은 `approach_goal`).
3. 판 사이 틈 0.58 m 라 수직 위파지가 불가능 → 손을 로봇 쪽으로 기울이는(0–81°) 후보를 만들고, 후보마다 IK 연속해(Lula 시드 + 무작위 시드)를 풀어
   **팔 링크 충돌 메시 ↔ 위/아래 판 · 옆판 · 뒷판** 간격(`retail_collision.py`)을 재서 여유를 만족하는 것만 쓴다. 3층은 팔이 닿는 한계라 접근 거리를 짧게, 간격 여유를 크게 두고, 팔꿈치 가지(J3 부호) 제한을 품목별로 둔다 (`level_overrides` · `q3_min_deg_by_item` · `q3_max_deg_by_item`).
4. 검증된 관절해 재생 → 양쪽 패드 접촉 후 조임 → 곧게 올림 → 로봇 쪽으로 수평으로 빼냄 → 진열대 밖에서 수직으로 낮춤 → UR 베이스 둘레 연속 궤도 운반 → spare 홈에 놓기 → 위로 후퇴 → 홈 복귀.
   운반 경로는 여러 시작 자세에서 풀어 **아래 단 품목과 간격이 있고 홈 복귀 관절 이동이 작은** 가지를 고른다 (국소 IK 가지가 시작 자세에 민감).
5. 트레이 재파지: 카메라를 홈 위로 → 깊이로 품목 윗면 직사각형 맞춤 → 수직 위파지 → 작업자 트레이 위로 운반 → 내려놓기 → 트레이 위 안착 검증 → 홈 복귀.
6. 접촉 감시: 팔 링크 ↔ 진열대 · 다른 품목 접촉이 한 번이라도 있으면 즉시 실패. 관절 누적 이동 ≤ 200°.

## 검증 결과 · 한계

기록은 `experiments/retail_display_grasp_v5/` (v5: 2층 단일 선반 · 100 mm 전구박스 · 앞쪽 바닥 밀착 안착 · 3종 GUI 검증) · `experiments/retail_display_grasp_v4/` (v4: 명시 작업장 → 트레이 매핑 · `engine_oil` 앞/뒤줄 6회 GUI 검증) · `experiments/retail_display_grasp_v3/` (v3: 3층 팔꿈치 가지 품목별 분리 후 재검증) · `experiments/retail_display_grasp_v2/` (v2: 2품목 × 3층 전체 흐름) · `experiments/retail_display_grasp/` (초기 파지·트레이 시험) 참고. 최종 일괄 시험 요약은 아래.

### 2층 단일 선반 · 100 mm 전구박스 · 앞쪽 바닥 밀착 안착 3종 GUI 검증 (`v5`, `origin/main` `db25832` 기준, 2026-12-17 16:29–16:48 KST, RTX 5080)

최신 `origin/main`(`db25832`: `scan_location: retail_shelf_scan`, 패키지 상대 임포트, 신규 `lift_1_tray (1.539, 1.515, yaw=90°)`) 위에 2층 단일 선반(`Shelf1`) · 100 mm `bulb_box` · 2 mm 평면 패드 캡 · `far` 줄 `+0.07 m` 뒷벽 이격 · 정사각형 좌우 평행 축(`180°`) · `carry_drop: false` · `level 1` `q3_min_deg: 0.0` / `lift_m: 0.055` · `fit_footprint` 정면 폭 보정 · 로봇 회전 대응 트레이 CV · 작업자 테이블 앞쪽(`near_edge_inset_m: 0.16`) 바닥 밀착 안착을 적용해 3종(`--level 1 --row far`)을 실제 GUI(`--gui --shot-camera`)에서 각 1회 검증했다. **3/3 PASS (충돌 0건 · 기울기 ≤ 0.14°)**. 상세는 `experiments/retail_display_grasp_v5/report.md`.

| 품목 | 층 / 줄 | run 해시 | 판정 | 접근 자세 (yaw / tilt / 간격) | 최종 안착 (`Tray1`) · 기울기 | wall |
|---|---|---|---|---|---|---|
| `engine_oil` | 2층(1) / far | `10b56580` | **PASS** | 135° / 35° / 0.167 m | `[1.513, 2.360, 0.450]` · 0.14° | 157 s |
| `washer_fluid` | 2층(1) / far | `85c87e99` | **PASS** | 3° / 0° / 0.159 m | `[1.506, 2.356, 0.450]` · 0.00001° | 160 s |
| `bulb_box` (100 mm) | 2층(1) / far | `70f75d12` | **PASS** | 180° / 0° / 0.043 m | `[1.502, 2.360, 0.500]` · 0.00001° | 160 s |

- 순수 계산 단위시험 `test_retail_plan` 16/16 OK. `tools/layout/check_shop.py`에서 `bulb_box` 8개 크기 일치 및 `shop.pgm`/`shop_collision.pgm` 차이 0 확인.
- `task.slot_provider` 훅은 그대로 유지해 작업자 트레이 PR과 바로 연동할 수 있다.

### (이전 기록) `experiments/retail_display_grasp_v4/` (v4: 명시 작업장 → 트레이 매핑 · `engine_oil` 앞/뒤줄 6회 GUI 검증) · `experiments/retail_display_grasp_v3/` (v3: 3층 팔꿈치 가지 품목별 분리 후 재검증) · `experiments/retail_display_grasp_v2/` (v2: 2품목 × 3층 전체 흐름) · `experiments/retail_display_grasp/` (초기 파지·트레이 시험) 참고. 최종 일괄 시험 요약은 아래.

### 명시 작업장 트레이 매핑 · 앞/뒤줄 6회 GUI 검증 (`v4`, 2026-12-17 12:40–13:05 KST)

작업자 트레이 목적지를 `workplaces.<workplace>.tray` → `worker_tray.tray_prim_by_workplace` 명시 매핑으로 바꾸고, `engine_oil` × 1·2·3층 × `near/far` 6회를 실제 Isaac Sim GUI(`--gui`)로 1회씩 실행했다. **앞줄(`near`) 3/3 PASS · 안쪽 줄(`far`) 0/3 FAIL**. 상세는 `experiments/retail_display_grasp_v4/report.md`.

| 층(index) | 줄 | 판정 | 결과 / 실패 지점 | wall |
|---|---|---|---|---|
| 1층(0) | near | PASS | `/World/Tray1/Top` 안착 (z 0.450 m) | 192 s |
| 1층(0) | far | FAIL | `ceiling_or_reach_infeasible` (후보 12개 모두 불가) | 295 s |
| 2층(1) | near | PASS | `/World/Tray1/Top` 안착 (z 0.450 m) | 187 s |
| 2층(1) | far | FAIL | `clamp_failed` (자세 도달 후 패드 접촉 실패, 충돌 0) | 264 s |
| 3층(2) | near | PASS | `/World/Tray1/Top` 안착 (z 0.450 m) | 255 s |
| 3층(2) | far | FAIL | `ceiling_or_reach_infeasible` (`--min-front-gap 0.08` 사용) | 256 s |

- 앞줄 PASS 3회는 모두 `lift_1 → lift_1_tray → /World/Tray1/Top` 매핑을 결과 JSON 에 기록했고 충돌 0건 · 최종 품목 z 0.450 m 였다.
- 안쪽 줄은 차체가 진열대에 0.28 m 더 가깝게 정차한다. 1·3층은 안전 간격/경유 자세 후보를 찾지 못했고, 2층은 기울기 55° 접근 자세(간격 0.043 m)까지 도달했지만 클램프 접촉이 성립하지 않았다. 안쪽 줄 파지·운반·안착은 후속 과제다.
- GIF·스크린샷은 사용자 요청으로 생략했다. GUI 실행 여부는 각 run `metadata.json` 의 `--gui` command 와 `result.json` `args.gui: true` 로 확인한다.
- 순수 계산 단위시험 15/15, `./test.sh` 264 passed.

### 후속 수정 배치 (`v3`, 2026-12-17 08:38–08:56 KST)

3층 `level_overrides` 의 팔꿈치 가지 제한을 공통 `q3_max_deg: 0.0` 에서 `q3_max_deg_by_item: {washer_fluid: 0.0}` 로 분리했다. `engine_oil` 3층은 제한을 풀어 J3 > 0 해(링크 간격 0.066 m)를 쓰고, `washer_fluid` 3층은 기존 J3 ≤ 0 해를 유지한다. 6조합 각 1회 + `engine_oil` 3층 반복 1회 = **7/7 PASS**.

| 품목 | 층(index) | run 해시 | 판정 | 결과 | wall |
|---|---|---|---|---|---|
| engine_oil | 2 (3층) | `e3b12052` | PASS | Tray1 안착 (z 0.450 m) | 184 s |
| washer_fluid | 2 (3층) | `30d0d3d5` | PASS | Tray1 안착 | 155 s |
| engine_oil | 2 (3층) | `c440ad9b` | PASS | Tray1 안착 (반복) | 184 s |
| engine_oil | 0 (1층) | `387843bc` | PASS | Tray1 안착 | 128 s |
| engine_oil | 1 (2층) | `59165b18` | PASS | Tray1 안착 | 121 s |
| washer_fluid | 0 (1층) | `2b775c30` | PASS | Tray1 안착 | 123 s |
| washer_fluid | 1 (2층) | `58fc590a` | PASS | Tray1 안착 | 140 s |

- v2 실패 원인: `engine_oil` 3층은 J3 ≤ 0 해(`q0=[15,-63,-19,-52,219,-142]`)를 골라 `carry_up` 에서 팔뚝이 쥔 병에 닿았다. J3 제한을 품목별로 나누자 J3 > 0 해(`q0=[15,-81,19,-72,219,-142]`)가 선택되어 충돌 0건으로 통과했다.
- 모든 PASS run 파지·트레이 재파지·작업자 트레이 안착 충돌 0건. 상세는 `experiments/retail_display_grasp_v3/report.md`.

### v2 최종 배치 (`v4`, 2026-12-17 05:24–05:41 KST)

`run.sh --item <품목> --level <index> --no-close-scan` 6조합 각 1회. 판정은 로그의 `[retail_test] RESULT:` 줄 기준 (종료 코드는 FAIL 도 0).

| 품목 | 층(index) | run 해시 | 판정 | 결과 / 실패 지점 | wall |
|---|---|---|---|---|---|
| engine_oil | 1 (2층) | `d82d6225` | PASS | 작업자 트레이 Tray1 안착 (품목 z 0.450 m) | 120 s |
| engine_oil | 2 (3층) | `4b0b1696` | FAIL | `collision: ur_forearm_link ↔ EngineOil_L2_C4_Rear/Body (단계 carry_up)` | 271 s |
| engine_oil | 0 (1층) | `99f55d72` | PASS | Tray1 안착 | 125 s |
| washer_fluid | 1 (2층) | `89e155b1` | PASS | Tray1 안착 | 138 s |
| washer_fluid | 2 (3층) | `fd8fd840` | PASS | Tray1 안착 | 223 s |
| washer_fluid | 0 (1층) | `09f89dc4` | PASS | Tray1 안착 | 131 s |

- 최종 v4 코드 **5/6 PASS**. 실패 1건은 3층 engine_oil — 운반 시작(`carry_up`)에서 팔뚝이 쥔 병에 닿았다. 운반 경로 후보 14개(실측·계획·섭동 12) 모두 아래 단 간격 0–8 mm · 홈 복귀 이동 최대 277° 로 여유가 없었다.
- PASS 5건은 파지·트레이 재파지·작업자 트레이 안착까지 충돌 0건, 작업자 트레이 윗면 0.450 m 와 품목 z 0.450 m 일치.

### 반복 시험 (v2 도구, 코드·설정을 고쳐 가며 3배치)

| 배치 | 시각 (KST) | 변경점 | PASS/6 | 실패 |
|---|---|---|---|---|
| 1차 | 02:36–02:48 | 단일 시작 자세 운반 경로 | 5/6 | washer_fluid 3층 `collision ... ↔ End_2 (단계 pre_via0)` |
| 2차 | 03:10–03:23 | 홈 복귀 한도·경로 보정 | 5/6 | washer_fluid 3층 `pre_via0` 동일 |
| 3차 (v4) | 05:24–05:41 | 운반 경로 후보 14개 중 홈 복귀 이동 최소 선택 | 5/6 | engine_oil 3층 `carry_up` (팔뚝 ↔ 쥔 병) |

- 1·2층(index 0·1) 네 조합은 세 배치 모두 PASS (12/12).
- 3층(index 2)은 v2 배치마다 실패 품목이 바뀌었다(워셔액 2회 → 엔진오일 1회). 배치 간 코드·설정이 달라 동일 조건 반복은 아니었다. 이후 v3 에서 3층 팔꿈치 가지 제한을 품목별로 분리해 7/7 PASS 로 해결했다.
- 초기 시험 `experiments/retail_display_grasp/`: engine_oil 파지→spare 홈 PASS, 기존 `ArmTask place tray` 대행은 `place_settle_failed`, bulb_box 는 `item_wider_than_gripper_opening` 안전 거부, washer_fluid 3층은 `ceiling_or_reach_infeasible` (각 1회, 설계 확인용).

한계 (정직하게):

- (v4 4층 진열대 기준) 4층 구조에서는 안쪽 줄(`--row far`)이 1·2·3층 모두 FAIL이었으나, v5 2층 단일 선반(`Shelf1`) + 뒷벽 이격(`+0.07 m`) + `standoff 1.00 m` 에서는 3종 모두 `far` PASS. 정적 점유를 피하려고 같은 층 가까운 줄 prim 을 비활성화하는 시험 전용 조작을 쓰며, 정차 위치가 진열대에 더 가까워 계획/클램프 실패가 난다. 3층 far 는 기본 앞면 여유 하한(0.150 m)에 못 미쳐 테스트용 `--min-front-gap 0.08` 로 실행했다.
- 3층(index 2)은 로봇 어깨 높이(0.73 m)에서 팔이 닿는 한계라 접근 자세 후보가 거의 없다(engine_oil 기울기 63° · washer_fluid 50°). v3 에서 품목별 J3 가지 제한으로 두 품목 모두 통과했지만 `engine_oil` 3층 2회 · `washer_fluid` 3층 1회 재시험뿐이라 반복 통계는 부족하다. 품목별 J3 제한은 현재 배치(C4·C7)에서 관측한 결과이므로 배치가 바뀌면 재검증해야 한다.
- (v5에서 해소) 전구박스는 100 mm 축소 + 2 mm 평면 패드 캡(순개구 124.5 mm)으로 `f2785d6f` PASS. 단, 3종 모두 각 1회 실행이며 `--row near` 및 다품목 연속 배치는 미검증.
- 근접 스캔(`close_scan`)은 꺼둠(`--no-close-scan`), 원거리 맞춤만 사용.
- Nav2 대신 작업자 트레이 앞 위치로의 이동은 시험에서 순간이동(teleport)으로 대체했다 (물리 주행 아님).
- 한 번에 한 품목만 시험했다. 여러 품목을 하나씩 올릴 때의 슬롯 선택(`worker_tray_index` · `slot_offsets_left_m`)은 NOT TESTED.
- 시험 스크립트 종료 코드는 FAIL 이어도 0 이라 `record_run` 의 status 는 믿을 수 없다. 판정은 `RESULT:` 줄로.
- 기존 `ArmTask('place','tray')` 는 키 큰 병(0.226–0.258 m)을 상정하지 않아 쓰지 않고, 트레이 재파지 · 하역을 `retail_place.py` 로 따로 만들었다.
- 실제 주행 · 실제 카메라 노이즈 · ROS 연동 NOT TESTED.

## 측정 환경

Isaac Sim 5.1 (v4 6회는 GUI 렌더링 `--gui`, v3 이전 기록은 headless), RTX 4060 Ti 8 GB, 물리 시뮬(모의 아님), 한 번 실행에 약 3–5 분.
