# 흡착 로봇 재고 박스 운반 시험 (교육장 GPU용)

main 의 정비소 환경에서 **robot3(흡착 하드웨어)** 가 대형 선반(`/World/LargeWarehouse`)의 `StockBox_*` (S · L)를 집어
**작업자 트레이(Tray1, 상판 z=0.80)** 위에 올리는 시험이다. 전구 박스(`/World/PartsRack/Box_*`, 0.14 m)는 다루지 않는다.

- 독립 시험 스크립트이다. ROS · HMI · RMF · 관제를 거치지 않고 Isaac Sim Python 만으로 돈다.
- PR #52 의 흡착 툴(4컵)에는 **형상만** 있고 흡착 물리가 없다. 이 스크립트가 세션 레이어에서만 Isaac 공식
  Surface Gripper(컵 위치 4개에 joint attach)를 붙인다. 원본 USD · 코드는 수정하지 않는다.
- Surface Gripper 는 진공 압력을 모사하지 않고 "접촉하면 joint 로 붙이는" 방식이다. `--coaxial-limit 900` · `--shear-limit 450`(N)은
  **시뮬 파라미터**이며 실제 흡착 용량이 아니다.

## 실행

```bash
cd isaacpjt/repair_shop/suction
export ISAAC=/home/rokey/isaacsim          # Isaac Sim 5.1 설치 경로 (python.sh 가 있는 곳)
# 박스 L (0.34x0.26x0.30 m · 5 kg): 베이스 트레이에 싣고 이동 (기본)
OUT=$HOME/suction_run_L ./run.sh --headless --box StockBox_1_1_1_L
# 박스 S (0.24x0.18x0.15 m · 1 kg): 팔에 든 채 이동 (S 는 팔 뒤쪽 베이스 트레이가 너무 낮아 --carry hand)
OUT=$HOME/suction_run_S ./run.sh --headless --box StockBox_1_1_4_S --carry hand
```

- GUI 로 보려면 `--headless` 를 뺀다. 렌더 없이 물리만 돌리려면 `--no-render` (개발 PC 에서 L 을 렌더 켬/끔으로 돌려 박스·베이스·TCP 궤적 5335 행의 차이가 0 임을 확인: 둘 다 제어 주기 240 Hz).
- 프레임 저장(GIF 용): `--gif-dir <폴더> --gif-dt 0.25` (렌더 켠 실행에서만).
- 실행 시간: L 약 180 s(sim) · 렌더 켠 헤드리스에서 실제 약 15분, `--no-render` 면 약 3분.
- 결과: `$OUT/result.json`(판정 · 측정값 · 단계별 이벤트), `$OUT/trace.csv`(30 Hz), `stdout.log`, `stderr.log`.

## 순서

1. robot3 를 선반 앞(서쪽을 봄)에 두고 시작 (Play 전 배치. 시험용이라 주행 구간은 선반 앞부터)
2. 위층 박스 윗면 흡착 → 15 cm 들기 → 팔 쪽으로 당기고 이웃 박스 위로 올리기
3. `tray`: 로봇 베이스 트레이에 내려놓고 팔을 접은 뒤 주행 / `hand`: 든 채로 먼저 0.7 m 뒤로 빠졌다가 주행
4. 선반 앞 → 통로(y=2.93) → Tray1 앞(2.9, 5.6, 서쪽을 봄)
5. (`tray`) 트레이에서 다시 흡착해 팔 베이스 축 주위 호로 앞쪽으로 이동 → Tray1 위에 내려놓기

## 판정 (`result.json` 의 `ok`)

Tray1 범위(x 0.9–2.1, y 5.2–6.0) 안, 박스 중심 z = 0.80 + 높이/2 ± 2 cm, 기울기 5° 미만. 시퀀스가 끝까지 진행되어야 한다.
함께 기록: `max_slip_m`(흡착 중 툴-박스 상대 이동), `base_tray_move_m`, `other_stock_boxes_moved_over_2cm`(선반의 다른 박스를 2 cm 넘게 건드렸는지).

## 로컬(개발 PC) 결과 · 1회씩 (조건: robot3 main 설정 그대로, 렌더 끔)

| 박스 | 방식 | 결과 | 비고 |
|---|---|---|---|
| StockBox_1_1_1_L | tray | 성공 | Tray1 (1.78, 5.60) 기울기 0° · 베이스 트레이 안에서 일시 기울기 7° · **옆 박스 StockBox_1_1_2_L 이 3.2 cm 밀림** |
| StockBox_1_1_4_S | hand | 성공 | Tray1 (1.78, 5.57) 기울기 0° · 다른 박스 영향 없음 |
| StockBox_1_1_4_S | tray | **실패** | 베이스 트레이가 팔 뒤쪽 낮은 곳이라 S 를 놓다가 박스가 기움 (z 0.48 에 TCP 도달 불가) |

## 알려진 한계 (시험 시 확인해 달라)

- 반복 · 위치 변동 시험 없음. 박스 조합당 1회만 돌렸다.
- L 을 집으러 팔을 접근시킬 때 옆 박스(`StockBox_1_1_2_L`)를 3.2 cm 건드린다(`neighbor_first_moved_at_step` 에 단계 기록: 개발 PC 에서는 `pre_top`, 즉 팔이 박스 위로 접근하는 관절 이동 중).
  선반 박스 사이 간격은 0.15 m. 원인은 확인하지 못했다.
- 위층 박스만 시험했다. 아래층은 위 선반판과의 간격이 0.10 m 라 윗면 흡착이 불가능해 앞면 흡착이 필요하며, 이 스크립트에는 없다.
- 선반 → Tray1 주행은 고정 경로(통로 y=2.93)이고 장애물 회피는 없다.
- 실제 흡착 용량 · 진공 압력은 검증하지 않았다.

## 시험 결과를 남길 때 (AGENTS.md)

`tools/experiment/record_run.py run` 으로 감싸 실행해 run ID · 시간 · 호스트/소프트웨어 버전 · Git SHA · 명령 · 종료 코드 ·
stdout/stderr 를 기록한다(`python3 tools/experiment/record_run.py run --help`). 실패한 실행도 지우지 말고 같이 남긴다.
렌더 켬/끔, 박스 이름, `--carry`, `--speed`, 힘 한계를 보고서에 적는다.

## 다중 박스 운반 (`suction_multibox.py`)

선반에서 L/S 박스를 CV로 확인해 집고, 로봇 트레이에 적재하고, 작업자 트레이(`Tray1`)에 내려놓는 다중 박스(L+S+S 등) 시퀀스.

- 흐름: 새 박스 정면 확인(`front_cv`) → 접근(`dock`) → 트레이 CV 스캔 후 -Y 구석으로 정리 → 잡을 박스 상공 확인(`top_cv`) → 흡착·적재 → `Tray1` 하역.
- 트레이 정리(`multibox_workflow.compact_for_incoming`): -Y 쪽에 틈이 있는 박스만 -Y 방향으로 살짝 들어(4 cm) 접촉할 때까지 밀어 붙인다. 박스는 한 번에 한 번만 옮기고, 접촉은 TCP 지연 4 mm로 감지해 멈춘다.
- J1 회전: 트레이가 팔 바로 뒤(약 180°)라 방향이 흔들려 한 바퀴 도는 문제를 막으려고 +J1 방향으로 고정했다.
- 테스트: `python3 -m unittest discover -s isaacpjt/repair_shop/suction/tests -v` (CPU). Isaac Sim 실행은 `suction_multibox.py --large 1 --small 2`.
- `--table-z` 기본값은 0.45 (#76 에서 `Tray1/2` 상판이 0.45 m 로 확정). `--lower-tray1`(시험 전용: `Tray1` 프림을 런타임에 `--table-z` 높이로 옮김)은 상판이 이미 0.45 m 면 움직이지 않는다.

**미완성:** 작업자 트레이(`Tray1`) 위에 마지막 박스를 놓는 하역(`front_hover`/`front_down`)은 아직 구현되지 않았다. 마지막 시험(`--table-z 0.45 --lower-tray1`, L 1 + S 2)은 로봇 트레이 적재 3개까지는 통과했고 `delivered=2/3`에서 `front_hover: TCP 미도달`로 멈췄다. 이 변경(J1 방향 고정)은 재시험하지 않았다.
