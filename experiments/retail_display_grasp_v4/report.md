# 진열서랍 품목 파지 → 로봇 트레이 spare → CV 재파지 → 작업자 트레이 (v4 · 명시 작업장 트레이 매핑 · 앞/뒤줄 6회 GUI 검증)

- 도구: `isaacpjt/repair_shop/retail_grasp/` (`run.sh` · `retail_pick_test.py`) · Isaac Sim 5.1 **GUI 렌더링**(`--gui`, `DISPLAY=:1`) · 물리(PhysX) · ROS 없음 · robot1 단독
- 조건: `v2` 3클래스 세그멘테이션(`retail_3cls`), 원거리 스캔만(`--no-close-scan`, tilt 0°), 층별 standoff(1·2층 1.0 m · 3층 0.9 m), 4층(index 3) 제외, 임시 스캔 웨이포인트 `(12.3, -5.9, -π/2)`, Nav2 구간은 순간이동 대역
- 대상: `engine_oil` × 1·2·3층(index 0·1·2) × 로봇 쪽 가까운 줄(`near`) / 안쪽 먼 줄(`far`) = 6회, 각 1회
- 환경: Isaac Sim 5.1 GUI · RTX 4060 Ti 8 GB · 호스트 `dbwlghks321-MS-7D77` · Linux-7.0.0-38-generic · 날짜 2026-12-17 (KST 12:40–13:05, UTC 03:40–04:05)
- 목적: 작업자 트레이 목적지를 `Tray1/Tray2` 위치 탐색 대신 관제 작업장 정차 위치 → 명시 트레이 prim 매핑으로 바꾼 뒤, 1·2·3층의 앞/뒤줄 6조합을 실제 GUI 렌더링 상태에서 검증한다.
- 가설: 명시 작업장 → 트레이 매핑으로 6조합 모두 충돌 없이 `/World/Tray1/Top` 에 안착한다.
- GIF 녹화는 사용자 지시(“gif는 됐으니까 그냥 6회 검증만 하고 PR 갱신해”)에 따라 생략했다. 모든 run 은 실제 GUI 창 렌더링 상태(`--gui`)로 실행했고 `--shot-camera` 는 쓰지 않았다.

## 변경 요약

- `retail_config.yaml`: `worker_tray.tray_prim_by_workplace` 에 `lift_1 → /World/Tray1/Top`, `lift_2 → /World/Tray2/Top` 명시. 3층 `level_overrides` 는 `engine_oil` J3 ≥ 0, `washer_fluid` J3 ≤ 0 으로 품목별 팔꿈치 가지를 제한한다(`q3_min_deg_by_item` · `q3_max_deg_by_item`).
- `retail_pick_test.py`: `--workplace`(기본 `lift_1`)로 `locations.yaml workplaces.<wp>.tray → locations.<name>` 정차 위치와 `worker_tray.tray_prim_by_workplace` prim 을 찾는다. `--row near|far`, `--min-front-gap`(테스트용 override), `--shot-camera`(선택) 추가. `far` 는 같은 층의 로봇 쪽 가까운 줄 품목 prim 을 세션 레이어에서 비활성화하고, 정차 전후 팔 자세를 `_BASE_TRAY_VIA_Q` 로 접어 둔다.
- `retail_place.py`: `RetailTrayPlace(tray_prim=...)` 로 작업자 트레이 prim 을 명시적으로 받고, 배치·안착·최종 검사에 같은 prim 을 쓴다. 기존 `Tray1/Tray2` AABB 탐색 제거. 운반/배치 단계 시각 로그 추가.
- `retail_runtime.py`: `q3_min_deg_by_item` 지원(기존 `q3_max_deg_by_item` 과 함께 품목별 J3 부호 제한).
- `README.md`: 새 옵션과 작업장 → 트레이 매핑, 앞/뒤줄 시험 조건, v4 결과 반영.

## 판정 기준

- `record_run.py` 의 `summary.json` `status` 와 프로세스 종료 코드는 FAIL 도 0/PASS 로 나온다. **판정은 각 run 로그의 마지막 `[retail_test] RESULT: PASS|FAIL` 줄**을 본다.
- PASS 조건: 파지·운반·트레이 재파지·작업자 트레이 안착 전 단계 충돌 0건, 품목이 명시 작업자 트레이 prim 윗면(z 0.450 m)에 안착.

## 결과

총 **6 run · 3 PASS / 3 FAIL**. 앞줄(`near`) 3/3 PASS, 안쪽 줄(`far`) 0/3 FAIL. wall 은 `metadata.json` 의 `wall_elapsed_s` (실제 시간, 시뮬레이션 시간 아님).

| 층(index) | 줄 | 판정 | 핵심 결과 / 실패 지점 | 접근 자세 (yaw / tilt / 링크 간격) | wall | run ID |
|---|---|---|---|---|---|---|
| 1층(0) | near | PASS | Tray1 안착 (1.507, 2.602, 0.450), pick 20.8 s / place 46.7 s, 충돌 0 | 135° / 60° / 0.022 m | 192.0 s | `run_20261217T034016983557Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_c4ad7c9e` |
| 1층(0) | far | FAIL | `ceiling_or_reach_infeasible` — 차체 앞면 여유 0.183 m 로 주행 성공, 접근 후보 12개 모두 불가(경유 실패 또는 링크 간격 −0.06 m) | — | 294.8 s | `run_20261217T034346286130Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_eb5591bd` |
| 2층(1) | near | PASS | Tray1 안착 (1.507, 2.598, 0.450), pick 18.8 s / place 47.6 s, 충돌 0 | 135° / 35° / 0.063 m | 187.2 s | `run_20261217T034841866738Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_c18e84c6` |
| 2층(1) | far | FAIL | `clamp_failed` — 차체 앞면 여유 0.183 m, 접근 자세 도달 후 14.8 s 에 `clamp timed out`, 충돌 0 | 133° / 55° / 0.043 m | 264.2 s | `run_20261217T035149830151Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_cc1e0e9a` |
| 3층(2) | near | PASS | Tray1 안착 (1.503, 2.601, 0.450), pick 26.1 s / place 47.5 s, 충돌 0 | 135° / 63° / 0.066 m | 254.6 s | `run_20261217T035638371260Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_a6d5d1a2` |
| 3층(2) | far | FAIL | `ceiling_or_reach_infeasible` — `--min-front-gap 0.08` 로 차체 앞면 여유 0.083 m 주행 성공, 접근 후보 12개 모두 불가 | — | 256.3 s | `run_20261217T040053757192Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_df9a3761` |

- PASS 3회 모두 작업장 `lift_1` → 정차 위치 `lift_1_tray` → 트레이 prim `/World/Tray1/Top` 매핑을 결과 JSON `stages.worker_tray_target` 에 기록했고, 최종 품목 위치 z 0.450 m · 트레이 윗면 z 0.450 m · 충돌 0건으로 일치했다.
- 3층 near(`q3_min_deg_by_item.engine_oil = 0.0`)는 기존 v3 와 같은 J3 > 0 해(기울기 63°, 링크 간격 0.066 m)로 통과했다.
- far 3회는 모두 차체가 진열대에 0.28 m 더 가깝게 정차한다(앞면 여유 1·2층 0.183 m · 3층 0.083 m). 안쪽 줄 품목(y≈−8.93 m)을 향한 접근 계획에서 1·3층은 안전 간격/경유 자세를 만족하는 후보를 찾지 못했고, 2층은 자세 도달 후 패드 양쪽 접촉이 성립하지 않아 `clamp timed out` 으로 실패했다. 충돌 감시 기록은 0건이다.
- far 실패는 `record_run` 종료 코드 0 · `summary.json status: PASS` 로 저장되어 있으나 위 판정은 로그의 `RESULT: FAIL` 기준이다.
- 순수 계산 단위시험 15/15 OK, 저장소 `./test.sh` **264 passed**.

## 해석

- 사용자 요청 변경(관제 작업장 → 명시 트레이 prim 매핑)은 앞줄 3층 전체에서 정상 동작했다. 기존 `Tray1/Tray2` 위치 탐색을 제거해도 `/World/Tray1/Top` 안착과 최종 검증이 일관되게 통과했다.
- 반면 `--row far` 도구는 안쪽 줄 품목 prim 을 비활성화하고 주행 자세를 접어 접근하는 데까지는 성공했지만, 현재 접근/파지 계획 설정으로는 3개 층 모두 안착에 이르지 못했다. 안쪽 줄은 로봇 정차 위치가 진열대에 더 가까워 팔 링크·패드의 진열대 여유와 파지 접촉 조건이 앞줄과 다른데, 이번 작업에서는 이 조건을 추가로 완화하거나 별도 전략을 적용하지 않았다.
- 사용자는 이후 GPU 컴퓨터에서 직접 실행해 확인하기로 했다. 안쪽 줄은 실패 원인을 그대로 남겼으므로 후속 작업에서 접근 후보/스탠드오프/파지 자세를 별도로 검증해야 한다.

## 한계 · NOT TESTED

- 안쪽 줄(`far`) 3층 모두 FAIL 이므로 안쪽 줄 파지·운반·작업자 트레이 안착은 **검증되지 않았다**. 특히 1·3층은 계획 단계 실패, 2층은 파지 클램프 실패로 실패 유형이 다르다.
- far 3층은 기본 진열대 앞면 여유 하한 0.150 m 를 만족하지 못해(실측 0.083 m) 테스트용 `--min-front-gap 0.08` override 를 사용했다. 이 override 는 차체 안전 기준을 완화한 것이므로 실제 적용 전 별도 판단이 필요하다.
- 시뮬레이션 물리(PhysX)와 Isaac Sim GUI 렌더링만 검증. 실제 카메라 노이즈·조명·실물 로봇·실제 주행 NOT TESTED.
- Nav2 구간(진열대 정면 → 작업자 트레이 앞)은 순간이동(teleport) 대역. 실제 주행 NOT TESTED.
- 한 번에 한 품목만 시험. 여러 품목 연속 적재·작업자 트레이 슬롯 선택 NOT TESTED.
- 4층(index 3)은 대상 제외. 전구박스는 그리퍼 개구(119 mm)보다 커서 의도적으로 안전 거부.
- 근접 스캔(`close_scan`)은 사용하지 않음(`--no-close-scan`).
- GIF·스크린샷 녹화는 생략했다. GUI 실행 여부는 각 run `metadata.json` 의 `command` 에 `--gui` 가 포함된 점과 `args.gui: true` 로 확인한다.
- 원본 긴 로그(`logs/stdout-stderr.log`, 6 run 합계 약 16 MB)는 `.gitignore` 로 제외되어 이 작업 PC 에만 있고 Git 에 없다. 각 run 폴더에는 판정·단계별 결과를 담은 경량 `result.json` 을 함께 복사했다.

## 코드 상태 (dirty 실행)

- 각 run `metadata.json` 은 `dirty: true`, branch `feat/retail-display-grasp`, commit `c335dc8f1756fc3b149d9d423b62086be12b7b99`, `dirty_paths` = `M experiments/experiment_index.csv` + 이번 변경 파일 4개(`retail_config.yaml` · `retail_pick_test.py` · `retail_place.py` · `retail_runtime.py`) (+ 첫 run 이후 `?? experiments/retail_display_grasp_v4/`).
- 실행 중 코드·설정을 바꾸지 않았고, 이 기록을 담는 커밋의 코드·설정 내용과 실행 시점 내용이 같다.
- `experiments/experiment_index.csv` 변경은 이 실험 커밋에 스테이징하지 않았다 (`experiments/README.md` 규칙).

## 재현

```bash
cd <repo>
export ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim
export DISPLAY=:1

rec() {
  tag=$1; lv=$2; row=$3; extra=${4:-}
  python3 tools/experiment/record_run.py run \
    --experiment retail_display_grasp_v4 \
    --purpose "진열서랍 engine_oil GUI 파지·운반·작업자 트레이 안착 6회 검증 ($tag)" \
    --hypothesis "명시 workplace→tray 매핑과 줄 선택 도구로 engine_oil $tag 가 충돌 없이 Tray1 에 안착한다" \
    --condition "Isaac Sim 5.1 GUI, engine_oil, level $lv, row $row ${extra:+min_front_gap override}, v2 retail_3cls, --no-close-scan, 물리 PhysX, Nav2 구간 teleport" \
    --isaac-version 5.1 -- \
    timeout 600 isaacpjt/repair_shop/retail_grasp/run.sh --out "/tmp/retail_v4_${tag}" \
      --gui --item engine_oil --level "$lv" --row "$row" --no-close-scan $extra
}

rec L0_near 0 near
rec L0_far  0 far
rec L1_near 1 near
rec L1_far  1 far
rec L2_near 2 near
rec L2_far  2 far "--min-front-gap 0.08"

# 순수 계산 단위시험 (15건) · 저장소 전체 단위시험
(cd isaacpjt/repair_shop/retail_grasp && python3 -m unittest test_retail_plan)
./test.sh
```

판정: 각 run `logs/stdout-stderr.log` 의 마지막 `[retail_test] RESULT:` 줄.

## 증거 위치

- run 별 보고서·메타데이터·요약·자원 그래프·경량 결과: `experiments/retail_display_grasp_v4/<run ID>/{report.md,metadata.json,summary.json,result.json,resources.csv,commands.sh,figures/}`
- 원본 로그(공유 안 함, 이 작업 PC 전용): `experiments/retail_display_grasp_v4/<run ID>/logs/stdout-stderr.log`
- 이전 기록(v3): `experiments/retail_display_grasp_v3/report.md`
- 이전 기록(v2 실패 포함): `experiments/retail_display_grasp_v2/report.md`
