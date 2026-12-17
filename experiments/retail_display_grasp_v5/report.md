# 진열서랍 품목 파지 → 로봇 트레이 spare → CV 재파지 → 작업자 트레이 (v5 · `origin/main` `db25832` 기준 3종 GUI 검증)

- 도구: `isaacpjt/repair_shop/retail_grasp/` (`run.sh` · `retail_pick_test.py`) · Isaac Sim 5.1 **GUI 렌더링**(`--gui --shot-camera`, `DISPLAY=:1`) · 물리(PhysX) · ROS 없음 · robot1 단독
- 기준 브랜치: `feat/retail-display-grasp-v5` (`origin/main` `db25832` 기반, 패키지 상대 임포트 · `scan_location: retail_shelf_scan` · `pocket` 스폰 · 신규 `lift_1_tray (1.539, 1.515, yaw=90°)` 반영)
- 조건: `v2` 3클래스 세그멘테이션(`retail_3cls`, `retail_3cls_seg_v2_best.pt`), 원거리 스캔만(`--no-close-scan`, tilt 0°), 2층 단일 선반(`Shelf1`, index 1), 100 mm 전구박스(`Box_1_*`), 2 mm 평면 패드 캡(`pad_cap: flat`), `standoff_m: 1.00`, `carry_drop: false`, `level 1` `q3_min_deg: 0.0` · `lift_m: 0.055`, Nav2 구간은 순간이동 대역
- 대상: 2층(`level 1`) 안쪽 줄(`--row far`) 기준 3품목(`engine_oil`, `washer_fluid`, `bulb_box`) 각 1회, 총 3회
- 환경: Isaac Sim 5.1 GUI · RTX 5080 (노트북 `IsaacSim01`) · Linux · 날짜 2026-12-17 (UTC 07:29–07:48, KST 16:29–16:48)

## 변경 요약 (`origin/main` `db25832` 대비)

- **장면 / 자산 (`environment_setting_robot1_nav_05.usd` · `repair_common/config/assets.yaml`)**:
  - 진열대를 2층 단일 선반(`Shelf1`, 윗면 `z=0.860 m`, 천장 없음)으로 단순화(1·3·4층 판·품목 제거, `End_0`/`End_2` 기둥 높이 축소).
  - `bulb_box` 크기를 140 mm → **100 mm**(`[0.100, 0.100, 0.100]`)로 축소하고, 2층 `Box_1_*` 8개 크기를 일치시킴.
  - `Shelf1` 안쪽(`far`) 줄 8개 품목을 `+y` 방향으로 `+0.07 m` 이동(`y=-8.93 → -8.86`)해 `EngineOil`이 뒷벽(`/World/WallBottom`, `y=-9.00`)을 15.1 mm 관통하던 물리 끼임 해소.
- **인식 / 계획 (`retail_plan.py` · `test_retail_plan.py`)**:
  - `fit_footprint`에 정면 변 길이 대비 관측 폭 부족 페널티를 추가해 원거리에서 65×105 mm 워셔액 앞면이 105 mm 긴 변과 90° 뒤집히는 모호성 해소(회귀 단위시험 포함 16/16 통과).
- **그리퍼 / 설정 (`retail_config.yaml`)**:
  - `scan_location: retail_shelf_scan` 유지 (`locations.yaml` 연동).
  - `retail_hardware`: 2 mm 평면 패드 캡(`pad_cap: flat, cap_layer_m: 0.002, cap_taper_m: 0.0`, 순개구 124.5 mm ≥ 124 mm).
  - `rack.levels: [1]`, `grasp.height_frac_by_item: {engine_oil: 0.72, washer_fluid: 0.76}`, `tilt_candidates_deg: [35, 0, ...]`, `carry_drop: false`, `level_overrides.1: {q3_min_deg: 0.0, lift_m: 0.055}`.
  - `worker_tray.near_edge_inset_m: 0.16`, `release_gap_m: 0.0` (`task.slot_provider` 훅 유지).
- **파지 / 운반 (`retail_runtime.py`)**:
  - 패키지 상대 임포트 유지 (`from . import retail_plan as rp` 등).
  - 정사각형(`bulb_box`) 좌우 평행 축(`0°/180°`) 우선 파지, 열린 단일 선반 단축 후퇴 fallback, 베이스 관절(J0 `±360°`) 한계 회피 양방향 공전, `carry_drop: false` 높이 유지 공전, `Shelf1` 회피 안전 홈 복귀.
- **트레이 재파지 / 작업자 트레이 안착 (`retail_place.py`)**:
  - 패키지 상대 임포트 유지.
  - 로봇 방향(`Rs`)에 맞춰 트레이 CV 탐색 반폭을 월드 좌표로 회전하고 높이 컷을 홈 테두리 위(`slot_depth + 0.015 m = 55 mm`)로 올려 트레이 테두리 오인식 제거(신규 `lift_1_tray yaw=90°` 포함 임의 방향 대응).
  - `slot_provider` 미연동 기본 위치를 로봇 쪽 테이블 가장자리(`near_edge_inset_m=0.16`, 신규 `lift_1_tray` 기준 `[1.500, 2.360]`)로 배치하고, 실측 잡은 높이 기반 테이블 바닥 접촉 감지(`bottom_z <= 0.452`) 후 밀착 릴리스.
- **시험 드라이버 (`retail_pick_test.py`)**:
  - `origin/main`의 `load_locations()` / `load_common('locations.yaml')` 키 참조 버그 수정(`load_locations()[cfg_r['scan_location']]`).
  - `far` 줄 추가 후진 제거(`standoff 1.00 m`), 팔 속도·대기시간 균형 조정, 방향 인식 `--shot-camera` 화각/시점 자동 전환.

## 결과

총 **3 run · 3/3 PASS** (`engine_oil`, `washer_fluid`, `bulb_box`, 2층 `level 1` · `--row far`, 실제 GUI 렌더링 `--gui --shot-camera`).

| 품목 | 층 / 줄 | 판정 | 접근 자세 (닫힘 yaw / 기울기 / 링크 간격) | 트레이 CV (크기 · 긴변 yaw) | pick / place (sim) | 최종 안착 위치 · 기울기 (충돌) | wall | run ID |
|---|---|---|---|---|---|---|---|---|
| `engine_oil` | 2층(1) / far | **PASS** | 135° / 35° / 0.167 m | 156×82 mm · 90° | 15.1 s / 32.3 s | `[1.513, 2.360, 0.450]` · 0.14° (충돌 0) | 156.6 s | `run_20261217T072934939863Z_IsaacSim01_retail_display_grasp_v5_10b56580` |
| `washer_fluid` | 2층(1) / far | **PASS** | 3° / 0° / 0.159 m | 103×65 mm · 87° | 16.6 s / 28.2 s | `[1.506, 2.356, 0.450]` · 0.00001° (충돌 0) | 159.7 s | `run_20261217T074104008387Z_IsaacSim01_retail_display_grasp_v5_85c87e99` |
| `bulb_box` (100 mm) | 2층(1) / far | **PASS** | 180° (좌우 평행) / 0° / 0.043 m | 98×95 mm · 0° | 15.5 s / 27.3 s | `[1.502, 2.360, 0.500]` · 0.00001° (충돌 0) | 159.9 s | `run_20261217T074614551082Z_IsaacSim01_retail_display_grasp_v5_70f75d12` |

- 세 품목 모두 신규 `lift_1_tray (1.539, 1.515, yaw=90°)` 정차점에서 트레이 CV가 품목 본체만 정확히 인식했고, 작업자 테이블 앞쪽 바닥 접촉 감지(`bottom_z = 0.4517–0.4518 m` vs 테이블 `0.4500 m`) 후 기울기 `0.14°` 이하로 똑바로 안착했다.
- `test_retail_plan`: **16/16 OK**.
- `tools/layout/check_shop.py`: `bulb_box` 장면 안 8개 크기 일치, `shop.pgm` / `shop_collision.pgm` 지도 차이 0, `retail_shelf_scan` / `retail_shelf` / `lift_1_tray` 모두 통과(`coop_stage_leader`/`follower` 2건은 `origin/main` 기존 실패).

## 한계 (정직하게)

- 각 품목당 1회씩(총 3회) 실행한 결과이며, 반복 통계는 부족하다.
- `engine_oil`(`10b56580`)은 `level 1: {q3_min_deg: 0.0, lift_m: 0.055}` 및 `fit_footprint` 보정 직전 실행이며(엔진오일은 이미 `J3=+89°`였음), `washer_fluid`(`85c87e99`)는 `lift_m: 0.055` 직전, `bulb_box`(`70f75d12`)는 최종 코드로 실행되었다.
- 앞줄(`--row near`), 다품목 연속 배치 및 `slot_provider` 실제 연동은 v5에서 NOT TESTED.
- 근접 스캔(`close_scan`), 실제 Nav2 주행(순간이동 대역 사용), 실제 카메라 노이즈, ROS 관제 노드 통합(`skill_registry.py`의 `bulb_box` 가드 해제 포함)은 NOT TESTED.
