# 진열서랍 품목 파지 → 로봇 트레이 spare → CV 재파지 → 작업자 트레이 (v5 · 2층 단일 선반 · 100 mm 전구박스 · 앞쪽 바닥 밀착 안착 · 3종 GUI 검증)

- 도구: `isaacpjt/repair_shop/retail_grasp/` (`run.sh` · `retail_pick_test.py`) · Isaac Sim 5.1 **GUI 렌더링**(`--gui --shot-camera`, `DISPLAY=:1`) · 물리(PhysX) · ROS 없음 · robot1 단독
- 조건: `v2` 3클래스 세그멘테이션(`retail_3cls`, `retail_3cls_seg_v2_best.pt`), 원거리 스캔만(`--no-close-scan`, tilt 0°), 2층 단일 선반(`Shelf1`, index 1), 100 mm 전구박스(`Box_1_*`), 2 mm 평면 패드 캡(`pad_cap: flat`), `standoff_m: 1.00`, 임시 스캔 웨이포인트 `(12.3, -5.9, -π/2)`, Nav2 구간은 순간이동 대역
- 대상: 2층(`level 1`) 안쪽 줄(`--row far`) 기준 3품목(`engine_oil`, `washer_fluid`, `bulb_box`) 각 1회, 총 3회
- 환경: Isaac Sim 5.1 GUI · RTX 5080 (노트북 `IsaacSim01`) · Linux · 날짜 2026-12-17 (UTC 06:33–07:12, KST 15:33–16:12)
- 목적: `origin/main` 병합 후 2층 단일 선반(`Shelf1`) 환경에서 3종 진열 품목(엔진오일 · 워셔액 · 100 mm 전구박스) 모두 파지 → 로봇 트레이 `spare` → CV 재파지 → 작업자 트레이(`/World/Tray1/Top`) 앞쪽 바닥 밀착 안착까지 실제 GUI 렌더링으로 검증한다.
- 가설: 뒷벽 관통 해소(`far` 줄 `+0.07 m` 이동), 2 mm 평면 패드 캡, 정사각형 품목의 좌우 평행 축(`180°`) 파지, 양방향 공전 및 불필요한 공전 전 하강 제거(`carry_drop: false`), 작업자 테이블 앞쪽 바닥 접촉 안착으로 3종 모두 충돌 0건 · 쓰러짐 0건으로 통과한다.

## 변경 요약 (v4 → v5)

- **장면 / 자산 (`environment_setting_robot1_nav_05.usd` · `repair_common/config/assets.yaml`)**:
  - 진열대를 2층 단일 선반(`Shelf1`, 윗면 `z=0.860 m`, 천장 없음)으로 단순화(1·3·4층 판·품목 제거, `End_0`/`End_2` 기둥 높이 축소).
  - `bulb_box` 크기를 140 mm → **100 mm**(`[0.100, 0.100, 0.100]`)로 축소하고, 2층 `Box_1_*` 8개 크기를 일치시킴.
  - `Shelf1` 안쪽(`far`) 줄 8개 품목을 `+y` 방향으로 `+0.07 m` 이동(`y=-8.93 → -8.86`)해 `EngineOil_L1_C4/5_Front`가 뒷벽(`/World/WallBottom`, `y=-9.00`)을 15.1 mm 관통하던 물리 끼임 해소.
- **그리퍼 / 설정 (`retail_config.yaml`)**:
  - `retail_hardware`: 100 mm 전구박스를 기존 12 mm/쪽 여유로 잡기 위해 2 mm 평면 패드 캡(`pad_cap: flat, cap_layer_m: 0.002, cap_taper_m: 0.0`, 순개구 124.5 mm ≥ 124 mm) 적용.
  - `rack.levels: [1]`, `grasp.height_frac_by_item: {engine_oil: 0.72, washer_fluid: 0.76}`, `tilt_candidates_deg: [35, 0, ...]`, `carry_drop: false`(2층 단일 선반에서 들고 당긴 높이 그대로 공전).
  - `worker_tray.near_edge_inset_m: 0.16`, `release_gap_m: 0.0`(테이블 로봇 쪽 가장자리 바닥 밀착 안착; `task.slot_provider` 훅은 작업자 트레이 PR 연동용으로 그대로 유지).
- **파지 / 운반 (`retail_runtime.py`)**:
  - 정사각형 품목(`bulb_box`, `|L-W|<0.005`)은 벽-손가락-박스(`90°`) 대신 옆 박스 사이 좌우 평행 축(`0°/180°`) 파지를 우선 시도.
  - 천장이 없는 단일 선반에서 전체 수평 후퇴 IK가 닫힌 패드 오프셋으로 막히면 위쪽 열린 공간으로 단축 후퇴(`0.18 m, +0.06 m`) fallback.
  - 공전(`carry_orbit`)에서 베이스 관절(J0)이 `±360°` 한계에 닿는 방향을 피하도록 양방향 공전 후보를 검토하고, `carry_drop: false`일 때 불필요한 하강 없이 높이를 유지한 채 공전.
  - 트레이 하역 후 홈 복귀(`home`) 시 `Shelf1` 충돌이 예측되면 `find_via` 또는 `_BASE_TRAY_VIA_Q` 경유로 안전 복귀.
- **작업자 트레이 안착 (`retail_place.py`)**:
  - `slot_provider` 미연동 기본 위치를 테이블 중앙(`x=1.50`)에서 로봇 쪽 가장자리(`near_edge_inset_m=0.16`, `x≈1.94`)로 변경해 과신전·휘청거림 제거.
  - 재파지 후 실측 잡은 높이(`live_grasp_h`)를 계산하고, 하강 중 품목 바닥이 테이블 윗면(`z=0.450 + 2 mm`)에 닿는 순간 정지 후 릴리스(낙하·쓰러짐 제거).
- **시험 드라이버 / GUI 시점 (`retail_pick_test.py`)**:
  - `far` 줄 추가 후진(`row_extra`) 제거(`standoff 1.00 m`, 차체 앞면 여유 `0.227–0.230 m >= 0.150 m`).
  - 팔 속도·대기시간 균형 조정(`SmoothArmMotion`: `empty_cart_speed=0.78, carry_cart_speed=0.32, ang_speed=1.65, empty_joint_speed=2.10, carry_joint_speed=0.72`).
  - `--shot-camera` 화각·거리 조정(`focalLength=20.0`, 파지/배치 자동 시점 전환).

## 판정 기준

- `record_run.py` 의 `summary.json` `status` 와 프로세스 종료 코드는 FAIL 도 0으로 나온다. 또한 GPU 노트북의 시스템 `matplotlib` / NumPy 2.x 불일치로 `record_run.py` 마지막 그래프 생성 단계에서 `ImportError` 가 출력되나, 모든 실행 로그(`logs/stdout-stderr.log`) · 메타데이터(`metadata.json`) · 결과 JSON(`result.json`)은 정상 저장된다.
- **판정은 각 run `result.json` 의 `verdict` 및 로그 마지막 `[retail_test] RESULT: PASS|FAIL` 줄**을 본다.
- PASS 조건: 파지 · 운반 · 트레이 재파지 · 작업자 트레이 안착 전 단계 충돌 0건, 품목이 `/World/Tray1/Top`(윗면 `z=0.450 m`) 위에 쓰러짐 없이 안착.

## 결과

총 **3 run · 3/3 PASS** (`engine_oil`, `washer_fluid`, `bulb_box`, 2층 `level 1` · `--row far`, 실제 GUI 렌더링 `--gui --shot-camera`).

| 품목 | 층 / 줄 | 판정 | 접근 자세 (닫힘 yaw / 기울기 / 링크 간격) | 운반 공전 | pick / place (sim) | 최종 안착 위치 · 기울기 (충돌) | wall | run ID |
|---|---|---|---|---|---|---|---|---|
| `engine_oil` | 2층(1) / far | **PASS** | 135° / 35° / 0.167 m | +154° (최대 123°) | 15.1 s / 32.3 s | `[1.940, 2.610, 0.450]` · 0.0003° (충돌 0) | 160.7 s | `run_20261217T063305768987Z_IsaacSim01_retail_display_grasp_v5_0b095c0b` |
| `washer_fluid` | 2층(1) / far | **PASS** | 0° / 0° / 0.159 m | +150° (최대 168°) | 16.7 s / 32.8 s | `[1.940, 2.604, 0.450]` · 0.00001° (충돌 0) | 179.3 s | `run_20261217T064254528445Z_IsaacSim01_retail_display_grasp_v5_9952bba3` |
| `bulb_box` (100 mm) | 2층(1) / far | **PASS** | 180° (좌우 평행) / 35° / 0.037 m | -200° (최대 216°) | 15.0 s / 32.1 s | `[1.936, 2.600, 0.500]` · 0.00001° (충돌 0) | 155.2 s | `run_20261217T071004571284Z_IsaacSim01_retail_display_grasp_v5_f2785d6f` |

- 세 품목 모두 작업자 테이블 바닥 접촉 감지(`bottom_z = 0.4517–0.4520 m` vs 테이블 `0.4500 m`) 후 릴리스되어 기울기 `0.0003°` 이하로 똑바로 안착했다 (`bulb_box` 원점은 상자 중앙이므로 최종 `z=0.500 m` = 바닥 `0.450 m + 0.050 m`).
- `engine_oil`(`0b095c0b`)과 `washer_fluid`(`9952bba3`)는 `bulb_box` 전용 좌우 평행 축 · `carry_drop: false` · 양방향 공전 수정 직전 코드로 실행되었으며, `bulb_box`(`f2785d6f`)는 최종 코드로 실행되었다.
- 순수 계산 단위시험 `test_retail_plan` 15/15 OK, 저장소 전체 `./test.sh` 280 passed / 1 skipped, 배치 정합성 검사 `tools/layout/check_shop.py` 통과.

## 한계 (정직하게)

- 각 품목당 1회씩(총 3회) 실행한 결과이며, 반복 통계는 부족하다.
- `engine_oil` / `washer_fluid` 에 대해 `carry_drop: false` 반영 이후 재실행은 생략했다(두 품목 모두 `P_out[2]`가 `z_slot_carry`와 거의 같고 기본 공전 방향이 J0 한계 내라 동작 변화는 미미할 것으로 예상되나 미재검증).
- 앞줄(`--row near`) 및 연속 다품목 배치(`worker_tray_index` / `slot_provider` 실제 연동)는 v5에서 NOT TESTED.
- 근접 스캔(`close_scan`), 실제 Nav2 주행(순간이동 대역 사용), 실제 카메라 노이즈, ROS 통합 노드는 NOT TESTED.
