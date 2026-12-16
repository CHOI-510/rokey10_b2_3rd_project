# 진열서랍 품목 파지 → 로봇 트레이 spare 홈 (초기 시험 v1)

- 도구: `isaacpjt/repair_shop/retail_grasp/` (`run.sh` · `retail_pick_test.py`) · Isaac Sim 5.1 headless · 물리(PhysX) · ROS 없음 · robot1 단독
- 조건: 진열서랍 스캔 → 메카넘 접근 → 기울인 손 파지 → 로봇 트레이 `spare` 홈 적재. 작업자 트레이 운반은 아직 없음 (v2 에서 추가).
- 환경: Isaac Sim 5.1 headless · RTX 4060 Ti 8 GB · 호스트 `dbwlghks321-MS-7D77` · Linux-7.0.0-38-generic · 날짜 2026-12-16 23:59–2026-12-17 00:09 KST (UTC 14:59–15:09)
- 목적: 접근 자세·파지 가능성·안전 거부 조건과 기존 `ArmTask place tray` 한계를 작은 비교로 확인한다.
- 판정: 각 run `logs/stdout-stderr.log` 의 `[retail_test] RESULT:` 줄 (`summary.json` status 는 종료 코드 기준이라 FAIL 도 PASS 로 나옴).

## 결과 (조건당 1회)

| 조건 | 판정 | 이유 | wall | run ID |
|---|---|---|---|---|
| engine_oil 파지 → spare 홈 (기울인 손 ≈69°) | PASS | 충돌 없이 spare 홈 안착 | 98.9 s | `run_20261216T145912812278Z_dbwlghks321-MS-7D77_retail_display_grasp_720c3b80` |
| engine_oil → 작업자 트레이를 기존 `ArmTask place tray` 로 대행 (실패 예상 확인) | FAIL | `place_settle_failed` | 148.9 s | `run_20261216T150052465108Z_dbwlghks321-MS-7D77_retail_display_grasp_0e14077b` |
| bulb_box 파지 시도 (140 mm > 그리퍼 열린 폭 119 mm) | FAIL (의도) | `item_wider_than_gripper_opening` — 안전 거부 | 31.9 s | `run_20261216T150322065539Z_dbwlghks321-MS-7D77_retail_display_grasp_52c292e2` |
| washer_fluid (진열대 우측 끝, 3층) 파지 시도 | FAIL | `ceiling_or_reach_infeasible` | 318.9 s | `run_20261216T150354692678Z_dbwlghks321-MS-7D77_retail_display_grasp_fc71ba56` |

- engine_oil 은 기울인 손 파지와 spare 홈 적재가 가능함을 확인했다.
- 기존 `ArmTask('place','tray')` 는 키 큰 병(0.226–0.258 m)을 상정하지 않아 `place_settle_failed` → v2 에서 `retail_place.py` 로 트레이 재파지·하역을 따로 만들었다.
- bulb_box 는 그리퍼 개구보다 커서 의도대로 거부됐고, washer_fluid 3층은 당시 설정에서 천장/도달 한계로 실패해 v2 에서 3층 전용 자세(`level_overrides`)로 다시 시험했다.

## 한계 · NOT TESTED

- 조건당 1회, 설계 확인용 시험. 통계 아님.
- 시뮬레이션 물리만 · 실제 주행 · 실제 카메라 노이즈 · ROS/관제 연동 NOT TESTED.
- 작업자 트레이 운반과 여러 품목 슬롯 선택은 v2 이후 범위 (이 시험에서는 NOT TESTED).
- 원본 긴 로그(`logs/stdout-stderr.log`, 4 run 합계 약 15 MB)는 Git 에 넣지 않았다(`experiments/.gitignore` 의 `*/run_*/logs/`). 이 작업 PC 에만 있으므로 다른 PC 에서는 재현으로 다시 얻어야 한다.

## 코드 상태 (dirty 실행)

- 각 run `metadata.json` 은 `dirty: true`, base commit `d8e6d561e1732dd81bb092795f41484d3201cc11`, branch `feat/retail-display-grasp`, `dirty_paths` = `M experiments/experiment_index.csv` + `?? experiments/retail_display_grasp/` + `?? experiments/retail_display_grasp_v2/` + `?? isaacpjt/repair_shop/retail_grasp/`.
- 실행 후 v1 관련 도구를 수정하지 않았다. 이 기록을 담은 커밋의 파일 내용과 실행 시점 코드가 같다.

## 재현

```bash
cd <repo>
export ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim
# engine_oil 파지 → spare 홈
isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_oil --item engine_oil --level 1 --no-close-scan
# 정식 기록 예
python3 tools/experiment/record_run.py run --experiment retail_display_grasp \
  --purpose "진열서랍 engine_oil 스캔→접근→파지→로봇 트레이 spare 홈 (Isaac Sim 5.1 headless, 물리)" \
  --isaac-version 5.1 -- \
  isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_oil --item engine_oil --level 1 --no-close-scan
```

판정: `logs/stdout-stderr.log` 의 마지막 `[retail_test] RESULT:` 줄.

## 증거 위치

- run 별 보고서·메타데이터·요약·자원 그래프: `experiments/retail_display_grasp/<run ID>/{report.md,metadata.json,summary.json,resources.csv,commands.sh,figures/}`
- 원본 로그(공유 안 함, 이 작업 PC 전용): `experiments/retail_display_grasp/<run ID>/logs/stdout-stderr.log`
- 후속 전체 흐름 시험: `experiments/retail_display_grasp_v2/report.md`
