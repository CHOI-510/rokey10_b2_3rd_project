# 진열서랍 품목 파지 → 로봇 트레이 spare → CV 재파지 → 작업자 트레이 (v3 · 3층 팔꿈치 가지 품목별 분리)

- 도구: `isaacpjt/repair_shop/retail_grasp/` (`run.sh` · `retail_pick_test.py`) · Isaac Sim 5.1 headless · 물리(PhysX) · ROS 없음 · robot1 단독
- 조건: `v2` 3클래스 세그멘테이션(`retail_3cls`), 원거리 스캔만(`--no-close-scan`, tilt 0°), 층별 standoff(1·2층 1.0 m · 3층 0.9 m), 4층(index 3) 제외, 임시 스캔 웨이포인트 `(12.3, -5.9, -π/2)`, Nav2 구간은 순간이동 대역
- 환경: Isaac Sim 5.1 headless · RTX 4060 Ti 8 GB · 호스트 `dbwlghks321-MS-7D77` · Linux-7.0.0-38-generic · Python 3 · 날짜 2026-12-17 (KST 08:38–08:56, UTC 2026-12-16 23:38–23:56)
- 목적: v2 최종 배치에서 남은 3층(index 2) `engine_oil` 운반 시작(`carry_up`) 팔뚝–쥔 병 충돌을 해결하고, 2품목 × 3층 전체 흐름을 다시 검증한다.
- 가설: 3층 접근 해의 팔꿈치 가지 제한(J3 부호)을 품목별로 나누면(`washer_fluid`만 J3 ≤ 0 유지, `engine_oil`은 제한 없음) 두 품목 모두 충돌 0건으로 작업자 트레이에 안착한다.

## 변경 요약

- `retail_config.yaml`: 3층 `level_overrides` 의 공통 `q3_max_deg: 0.0` 를 `q3_max_deg_by_item: {washer_fluid: 0.0}` 로 교체.
- `retail_runtime.py`: `plan_chain` 에서 `q3_max_deg_by_item[item_id]` 를 우선 적용하고 없으면 기존 `q3_max_deg` 를 사용한다.
- 근거: v2 최종 배치에서 `engine_oil` 3층은 J3 ≤ 0 접근 해(`q0=[15,-63,-19,-52,219,-142]`, 링크 간격 0.119 m)를 골라 `carry_up` 에서 `ur_forearm_link ↔ EngineOil_L2_C4_Rear/Body` 충돌이 났다. v2 이전 통과 실행들은 J3 > 0 접근 해(링크 간격 0.066 m)를 골라 운반 경로 `[82, 75, 128, 171, 111, 118]°` 로 통과했다. 반면 `washer_fluid` 3층은 J3 ≤ 0 해(`q0=[-27,-68,-29,-40,-70,163]`)에서 운반 간격이 유지된다.

## 판정 기준

- `summary.json` 의 `status` / 종료 코드는 프로세스 종료 기준이라 FAIL 도 0/PASS 로 나온다. **판정은 각 run `logs/stdout-stderr.log` 의 `[retail_test] RESULT: PASS|FAIL` 줄**을 본다.
- PASS 조건: 파지·운반·트레이 재파지·작업자 트레이 안착 전 단계 충돌 0건, 품목이 작업자 트레이 윗면(z 0.450 m)에 안착.

## 결과

총 **7 run / 7 PASS**. 6조합(2품목 × 3층) 각 1회 + `engine_oil` 3층 안정성 확인 1회 추가. wall 은 `metadata.json` 의 `wall_elapsed_s` (실제 시간, 시뮬레이션 시간 아님).

| 품목 | 층(index) | 판정 | 접근 자세 (yaw / tilt / 링크 간격) | 운반 경로 관절 누적 (°) | 결과 | wall | run ID |
|---|---|---|---|---|---|---|---|
| engine_oil | 2 (3층) | PASS | 135° / 63° / 0.066 m | [81, 74, 128, 173, 111, 119] | Tray1 안착 (1.487, 2.602, 0.450) | 183.8 s | `run_20261216T233837559949Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_e3b12052` |
| washer_fluid | 2 (3층) | PASS | 179° / 50° / 0.096 m | [159, 114, 190, 101, 13, 33] | Tray1 안착 (1.474, 2.604, 0.450) | 154.8 s | `run_20261216T234155380974Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_30d0d3d5` |
| engine_oil | 2 (3층) | PASS | 135° / 63° / 0.066 m | [82, 74, 128, 172, 112, 119] | Tray1 안착 (1.498, 2.594, 0.450) | 183.7 s | `run_20261216T234430930646Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_c440ad9b` |
| engine_oil | 0 (1층) | PASS | 135° / 60° / 0.022 m | [89, 87, 34, 115, 102, 112] | Tray1 안착 (1.498, 2.599, 0.450) | 127.8 s | `run_20261216T234749236045Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_387843bc` |
| engine_oil | 1 (2층) | PASS | 135° / 35° / 0.063 m | [118, 18, 23, 45, 54, 96] | Tray1 안착 (1.490, 2.599, 0.450) | 120.7 s | `run_20261216T234957762034Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_59165b18` |
| washer_fluid | 0 (1층) | PASS | 179° / 50° / 0.086 m | [135, 74, 25, 112, 26, 50] | Tray1 안착 (1.503, 2.635, 0.450) | 122.7 s | `run_20261216T235159156279Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_2b775c30` |
| washer_fluid | 1 (2층) | PASS | 179° / 50° / 0.095 m | [132, 8, 16, 38, 27, 51] | Tray1 안착 (1.494, 2.610, 0.450) | 139.7 s | `run_20261216T235402602278Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_58fc590a` |

- `engine_oil` 3층은 두 실행 모두 같은 J3 > 0 접근 해(`q0=[15,-81,19,-72,219,-142]`, 링크 간격 0.066 m)와 같은 운반 경로를 선택해 충돌 0건으로 통과했다.
- `washer_fluid` 3층은 `elbow_skip: 2` 로 J3 > 0 해를 제외하고 기존 통과 해(`q0=[-27,-68,-29,-40,-70,163]`, 링크 간격 0.096 m)를 유지해 통과했다.
- 모든 PASS run 에서 파지·트레이 재파지·작업자 트레이 하역 충돌 기록은 0건이고, 작업자 트레이 `Tray1` 윗면 z 0.450 m 와 품목 z 0.450 m 가 일치했다.
- 순수 계산 단위시험 15/15 OK, 저장소 `./test.sh` 264 passed.

## 해석

- v2 최종 배치의 3층 실패는 접근 자세의 링크 간격이 좁아서가 아니라(0.119 m 로 더 넓었음) J3 ≤ 0 팔꿈치 가지가 운반 시작 시 팔뚝을 쥔 병 쪽으로 접는 것이 원인이었다. 품목별로 안전한 J3 부호가 다르므로 3층 제한을 품목별 설정으로 분리하니 두 품목 모두 통과했다.
- 1·2층은 `level_overrides` 가 적용되지 않아 변경 전후 코드 경로가 같고, 이번 배치에서도 4조합 모두 PASS 했다.

## 한계 · NOT TESTED

- `engine_oil` 3층은 이번 배치에서 2회 연속 PASS(동일 접근 해)했지만, `washer_fluid` 3층은 1회만 재시험했다. 3층은 여전히 접근 해가 기울기 63°(엔진오일) / 50°(워셔액) 한 가지씩이고 아래 단 품목 간격이 수 mm–수십 mm 로 좁아 반복 통계(예: 10회 이상)는 확보하지 않았다.
- 품목별 J3 제한은 현재 진열대 배치(C4 엔진오일 · C7 워셔액)에서 관측한 결과에 근거한 설정이다. 품목 위치나 진열대 배치가 바뀌면 다시 검증해야 한다.
- 시뮬레이션 물리(PhysX)만 검증. 실제 카메라 노이즈·조명·실물 로봇·실제 주행 NOT TESTED.
- Nav2 구간(진열대 정면 → 작업자 트레이 앞)은 순간이동(teleport) 대역. 실제 주행 NOT TESTED.
- 한 번에 한 품목만 시험. 여러 품목 연속 적재·작업자 트레이 슬롯 선택 NOT TESTED.
- 4층(index 3)은 대상 제외. 전구박스는 그리퍼 개구(119 mm)보다 커서 의도적으로 안전 거부.
- 근접 스캔(`close_scan`)은 사용하지 않음(`--no-close-scan`).
- 원본 긴 로그(`logs/stdout-stderr.log`, 7 run 합계 약 24 MB)와 실행 시 설정 스냅샷은 `.gitignore` 로 제외되어 이 작업 PC 에만 있고 Git 에 없다. 다른 PC 에서는 재현으로 다시 얻어야 한다.

## 코드 상태 (dirty 실행)

- 각 run `metadata.json` 은 `dirty: true`, branch `feat/retail-display-grasp`, base commit `d051a11dbf7d9081f29038c1caf0a7931252483e`, `dirty_paths` = `M experiments/experiment_index.csv` + `M isaacpjt/repair_shop/retail_grasp/retail_config.yaml` + `M isaacpjt/repair_shop/retail_grasp/retail_runtime.py` + `?? experiments/retail_display_grasp_v3/`.
- 실행 중 코드·설정을 바꾸지 않았고, 이 기록을 담는 커밋의 `retail_runtime.py` · `retail_config.yaml` 내용과 실행 시점 내용이 같다.
- `experiments/experiment_index.csv` 변경은 이 실험 커밋에 스테이징하지 않았다 (`experiments/README.md` 규칙).

## 재현

```bash
cd <repo>
export ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim
rec() { item=$1; lv=$2; tag=$3; python3 tools/experiment/record_run.py run \
  --experiment retail_display_grasp_v3 \
  --purpose "진열서랍 $item ${lv}층(index) 전체 흐름 (3층 팔꿈치 가지 제한을 품목별로 분리)" \
  --hypothesis "$item 3층이 품목별 팔꿈치 가지 제한으로 충돌 없이 작업자 트레이에 안착한다" \
  --condition "v2 retail_3cls, 스캔 tilt 0°, 층별 standoff, 4층 제외, 임시 스캔 웨이포인트, 3층 elbow 제한 washer_fluid만" \
  --isaac-version 5.1 -- \
  isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_v3_${tag} --item $item --level $lv --no-close-scan; }
rec engine_oil 2 oil_L2_1
rec washer_fluid 2 washer_L2_1
rec engine_oil 2 oil_L2_2
rec engine_oil 0 oil_L0
rec engine_oil 1 oil_L1
rec washer_fluid 0 washer_L0
rec washer_fluid 1 washer_L1
# 순수 계산 단위시험 (15건)
(cd isaacpjt/repair_shop/retail_grasp && python3 -m unittest test_retail_plan)
```

판정: 각 run `logs/stdout-stderr.log` 의 마지막 `[retail_test] RESULT:` 줄.

## 증거 위치

- run 별 보고서·메타데이터·요약·자원 그래프: `experiments/retail_display_grasp_v3/<run ID>/{report.md,metadata.json,summary.json,resources.csv,commands.sh,figures/}`
- 원본 로그(공유 안 함, 이 작업 PC 전용): `experiments/retail_display_grasp_v3/<run ID>/logs/stdout-stderr.log`
- 이전 기록(v2 실패 포함): `experiments/retail_display_grasp_v2/report.md`
- 초기 시험(디자인 확인): `experiments/retail_display_grasp/report.md`
