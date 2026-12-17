# 진열서랍 품목 파지 → 로봇 트레이 spare → CV 재파지 → 작업자 트레이 (v2)

- 도구: `isaacpjt/repair_shop/retail_grasp/` (`run.sh` · `retail_pick_test.py`) · Isaac Sim 5.1 headless · 물리(PhysX) · ROS 없음 · robot1 단독
- 조건: `v2` 3클래스 세그멘테이션(`retail_3cls`), 원거리 스캔만(`--no-close-scan`, tilt 0°), 층별 standoff(1·2층 1.0 m · 3층 0.9 m), 4층(index 3) 제외, 임시 스캔 웨이포인트 `(12.3, -5.9, -π/2)`, Nav2 구간은 순간이동 대역
- 환경: Isaac Sim 5.1 headless · RTX 4060 Ti 8 GB · 호스트 `dbwlghks321-MS-7D77` · Linux-7.0.0-38-generic · Python 3 · 날짜 2026-12-17 (KST 02:36–05:41, UTC 2026-12-16 17:36–20:39)
- 목적: 진열대에서 요청 품목을 스캔·접근·파지해 로봇 트레이 `spare` 홈에 놓고, 트레이 안 품목을 CV 로 다시 잡아 작업자 트레이(`Tray1|2`)에 안착시킨다.
- 가설: 1·2·3층(index 0·1·2)의 `engine_oil` · `washer_fluid` 가 충돌 0건으로 작업자 트레이에 안착한다.

## 판정 기준

- `summary.json` 의 `status` / 종료 코드는 프로세스 종료 기준이라 FAIL 도 0/PASS 로 나온다. **판정은 각 run `logs/stdout-stderr.log` 의 `[retail_test] RESULT: PASS|FAIL` 줄**을 본다.
- PASS 조건: 파지·운반·트레이 재파지·작업자 트레이 안착 전 단계 충돌 0건, 품목이 작업자 트레이 윗면(z 0.450 m)에 안착.

## 결과

### 최종 배치 (`v4`, KST 05:24–05:41)

6조합 각 1회, 총 **5 PASS / 1 FAIL**. wall 은 `summary.json` 의 `wall_elapsed_s` (실제 시간, 시뮬레이션 시간 아님).

| 품목 | 층(index) | 판정 | 실패 지점 / 비고 | wall | run ID |
|---|---|---|---|---|---|
| engine_oil | 0 (1층) | PASS | Tray1 안착 (품목 z 0.450 m) | 124.6 s | `run_20261216T203128100454Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_99f55d72` |
| engine_oil | 1 (2층) | PASS | Tray1 안착 | 119.8 s | `run_20261216T202456282777Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_d82d6225` |
| engine_oil | 2 (3층) | FAIL | `collision: ur_forearm_link ↔ EngineOil_L2_C4_Rear/Body (단계 carry_up)` | 270.6 s | `run_20261216T202656804812Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_4b0b1696` |
| washer_fluid | 0 (1층) | PASS | Tray1 안착 | 130.6 s | `run_20261216T203934995515Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_09f89dc4` |
| washer_fluid | 1 (2층) | PASS | Tray1 안착 | 137.6 s | `run_20261216T203333373661Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_89e155b1` |
| washer_fluid | 2 (3층) | PASS | Tray1 안착 | 222.6 s | `run_20261216T203551715459Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_fd8fd840` |

- 실패 1건: 3층 engine_oil 은 접근·파지·리프트까지 통과했으나 운반 시작(`carry_up`)에서 팔뚝(`ur_forearm_link`)이 쥔 병(`EngineOil_L2_C4_Rear/Body`)에 닿았다. 운반 경로 후보 14개(실측 시작·계획 시작·섭동 12) 모두 아래 단 품목 간격 0–8 mm · 홈 복귀 이동 최대 277° 로 여유가 없었다 (로그 `운반 경로 후보` 줄).
- PASS 5건은 최종 위치가 모두 작업자 트레이 `Tray1` (x≈1.49–1.52, y≈2.60–2.62, z 0.450 m), 트레이 윗면 0.450 m 와 일치.

### 반복 배치 (코드·설정을 고치며 3배치, 각 6조합 1회)

| 배치 | 시각 (KST) | 변경점 | PASS/6 | 실패 |
|---|---|---|---|---|
| 1차 | 02:36–02:48 | 단일 시작 자세 운반 경로 | 5/6 | washer_fluid 3층 `collision: gripper_left_inner_finger_pad/rubber_cap_taper ↔ End_2 (단계 pre_via0)` |
| 2차 | 03:10–03:23 | 홈 복귀 한도·운반 경로 보정 | 5/6 | washer_fluid 3층 `pre_via0` 동일 |
| 3차 (v4) | 05:24–05:41 | 운반 경로 후보 14개 중 홈 복귀 이동 최소 선택 | 5/6 | engine_oil 3층 `carry_up` (팔뚝 ↔ 쥔 병) |

- 배치 1·2차 run ID (표 순서: engine_oil 1→2→0, washer_fluid 1→2→0층):
  - 1차: `run_20261216T173633355933Z_..._8dd8b423` · `run_20261216T173824900550Z_..._fdd14052` · `run_20261216T174107258771Z_..._0f6b9d50` · `run_20261216T174308588425Z_..._49eb67c6` · `run_20261216T174509933041Z_..._c0e76250` (FAIL) · `run_20261216T174611296282Z_..._53c64729`
  - 2차: `run_20261216T181028755352Z_..._37f54037` · `run_20261216T181224211559Z_..._75fee5f3` · `run_20261216T181514551726Z_..._b17215ea` · `run_20261216T181720895274Z_..._f7c5cecc` · `run_20261216T181942272412Z_..._ced1aae8` (FAIL) · `run_20261216T182049594035Z_..._4a99e5c2`
  - 공통 접미사: `_dbwlghks321-MS-7D77_retail_display_grasp_v2_<해시>` · 전체 경로 `experiments/retail_display_grasp_v2/<run ID>/`
- 1·2층(index 0·1) 네 조합은 세 배치 모두 PASS (12/12).
- 3층(index 2)은 배치마다 실패 품목이 바뀌었다(워셔액 2회 → 엔진오일 1회). 배치 간 코드·설정이 달라 동일 조건 반복은 아니며, 3층 간헐 실패는 아직 남아 있다.

## 해석

- 1·2층(index 0·1)은 두 품목 모두 3배치 연속 통과해 재현성이 있다.
- 3층(index 2)은 팔이 닿는 한계라 접근 자세 후보가 기울기 63° 한 가지뿐이고, 운반 경로도 아래 단 품목 간격이 수 mm 수준이다. 운반 경로 후보를 늘려 워셔액 3층은 통과했지만 엔진오일 3층 운반 시작에서 팔뚝이 쥔 병에 닿았다.
- 초기 시험 `experiments/retail_display_grasp/` 에서 engine_oil 파지→spare 홈은 PASS, 기존 `ArmTask place tray` 대행은 `place_settle_failed`, bulb_box 는 `item_wider_than_gripper_opening` 안전 거부, washer_fluid 는 `ceiling_or_reach_infeasible` 로 확인한 뒤 v2 구조로 확장했다.

## 한계 · NOT TESTED

- 조건당 1회씩, 총 18 run(3배치)의 기록이며 동일 코드 반복 통계는 아니다.
- 시뮬레이션 물리(PhysX)만 검증. 실제 카메라 노이즈·조명·실물 로봇·실제 주행 NOT TESTED.
- Nav2 구간(진열대 정면 → 작업자 트레이 앞)은 순간이동(teleport) 대역. 실제 주행 NOT TESTED.
- 한 번에 한 품목만 시험. 여러 품목 연속 적재·작업자 트레이 슬롯 선택(`worker_tray_index` · `slot_offsets_left_m`) NOT TESTED.
- 3층(index 2) 간헐 실패 해결 필요. 4층(index 3)은 대상 제외.
- 전구박스는 그리퍼 개구(119 mm)보다 커서 의도적으로 안전 거부(에셋 축소 후 재시험 필요).
- 근접 스캔(`close_scan`)은 사용하지 않음(`--no-close-scan`). 원거리 스캔만 검증.
- 판정 스크립트 종료 코드는 FAIL 이어도 0 이라 `record_run` 의 `status` 는 신뢰할 수 없다 (위 판정 기준 참고).
- 원본 긴 로그(`logs/stdout-stderr.log`, 18 run 합계 약 67 MB)와 실행 시 설정 스냅샷·스크래치 로그(이 작업 PC 의 `/tmp/claude-1000/-home-dbwlghks321-orca-workspaces-ws-cobot3-pjt-main/5a4b43b9-3ff0-497d-beab-96d91435722b/scratchpad/`, 약 415 MB)는 Git 에 넣지 않았다. `.gitignore` 로 `logs/` 가 제외되어 이 작업 PC 에만 있고 다른 PC 에서는 재현으로 다시 얻어야 한다.

## 코드 상태 (dirty 실행)

- 각 run `metadata.json` 은 `dirty: true`, base commit `d8e6d561e1732dd81bb092795f41484d3201cc11`, branch `feat/retail-display-grasp`, `dirty_paths` = `M experiments/experiment_index.csv` + `?? experiments/retail_display_grasp/` + `?? experiments/retail_display_grasp_v2/` + `?? isaacpjt/repair_shop/retail_grasp/`.
- 실행 당시 시험 도구(`isaacpjt/repair_shop/retail_grasp/`)는 아직 커밋 전(untracked)이었고, 최종 배치(`v4`) 실행 후 코드를 수정하지 않았다. 이 기록을 담은 커밋의 파일 내용과 실행 시점 코드가 같다.
- `experiments/experiment_index.csv` 변경은 이 실험 커밋에 스테이징하지 않았다 (`experiments/README.md` 규칙).

## 재현

```bash
cd <repo>
export ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim
rec() { item=$1; lv=$2; python3 tools/experiment/record_run.py run \
  --experiment retail_display_grasp_v2 \
  --purpose "진열서랍 $item ${lv}층(index) 스캔→접근→파지→로봇 트레이 spare→CV 재파지→작업자 트레이 (Isaac Sim 5.1 headless, 물리, Nav2 구간은 순간이동 대역)" \
  --hypothesis "[재시험 v4 최종] $item index $lv 가 충돌 0건으로 작업자 트레이에 안착한다" \
  --condition "v2 retail_3cls, 스캔 tilt 0°, 층별 standoff, 4층 제외, 임시 스캔 웨이포인트" \
  --isaac-version 5.1 -- \
  isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_rec4_${item}_L$lv --item $item --level $lv --no-close-scan; }
for it in engine_oil washer_fluid; do for lv in 1 2 0; do rec $it $lv; done; done
# 단독 실행 예
isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_oil --item engine_oil --level 1 --no-close-scan
# 순수 계산 단위시험 (15건)
(cd isaacpjt/repair_shop/retail_grasp && python3 -m unittest test_retail_plan)
```

판정: 각 run `logs/stdout-stderr.log` 의 마지막 `[retail_test] RESULT:` 줄.

## 증거 위치

- run 별 보고서·메타데이터·요약·자원 그래프: `experiments/retail_display_grasp_v2/<run ID>/{report.md,metadata.json,summary.json,resources.csv,commands.sh,figures/}`
- 원본 로그(공유 안 함, 이 작업 PC 전용): `experiments/retail_display_grasp_v2/<run ID>/logs/stdout-stderr.log`
- 초기 시험(디자인 확인): `experiments/retail_display_grasp/report.md`
