# PR #35 기본 파지 회귀 및 0.80 m 스패너 검증

IsaacSim16의 Isaac Sim 5.1.0-rc.19와 RTX 5080에서 도메인 138을 사용해 A→B→C를 순차 실행했다. A는 실행 당시 최신 main `9222824d3389a2cc012ff39265b8006f051c2d6d`의 독립 아카이브이고 B/C는 `b369a23` 및 해당 run의 `config/optin.diff`로 식별된다. 이후 최신 main `43f62e2130907e4d61efb3b252d7eb7661189d88`의 새 규칙을 적용했다. 두 main 사이 arm/robots 설정과 파지 코드 및 자산은 동일하며 차량·리프트 설정만 별도로 바뀌었다.

| 실행 | 종료 코드 | 바닥 접촉 | 2초 변위 | 기울기 | 예상 밖 접촉 | 홈 복귀 | Run ID |
|---|---:|---|---:|---:|---:|---|---|
| A · main 기본 | 0 | 확인 | 0.02 mm | 1.77° | 0 | 완료 | run_20261214T030123916272Z_IsaacSim16_pr35_A_spanner_2573d1b4 |
| B · PR 기본 | 0 | 확인 | 0.02 mm | 1.77° | 0 | 완료 | run_20261214T030556961871Z_IsaacSim16_pr35_B_spanner_c2155c0e |
| C · PR 0.80 m | 0 | 확인 | 0.15 mm | 1.78° | 0 | 완료 | run_20261214T030931090501Z_IsaacSim16_pr35_C_spanner_0cf283b6 |

각 행은 실제 PhysX 1회다. 마지막 2초의 시뮬레이션 시간 위치 표본을 기준으로 변위를 계산했다. plate 접촉은 검증 단계의 실제 바닥 상대 prim, 홈 복귀는 관절 오차 조건을 통과한 `swing_back` 완료를 사용했다. [측정 CSV](physics.csv)와 [JSON](physics.json)에 시뮬레이션·벽시계 시간도 기록했다.

CPU `bff267a3`에서 세 품목 기본/기존 명령/명시적 USD 패드 인자를 main과 비교했고 스패너 전용 인자 검증, Python·셸 구문, YAML, diff 검사를 통과했다. 공식 `./test.sh` `0043e376`은 106개 통과했다. 소켓렌치·드릴 물리, 관제 스모크, GUI 및 실로봇은 범위 밖이며 NOT TESTED다. 과거의 초기 충돌 및 25000 Hz 낙하 진단은 이전 보고서에 있다.

## 재현

```bash
E=$(mktemp -d /tmp/pr35-optin.XXXXXXXX)
mkdir "$E/main"
git archive 9222824 isaacpjt/repair_shop repair_equipment/asset | tar -x -C "$E/main"
bash experiments/pr35_grasp/usd.sh "$E"
bash experiments/pr35_optin/run.sh "$E" A
bash experiments/pr35_optin/run.sh "$E" B
bash experiments/pr35_optin/run.sh "$E" C
python3 experiments/pr35_optin/check_cli.py
```

A/B/C는 동일한 전방 장착 복사본 `front.usd`를 읽는다. 실측 자산 SHA-256은 `113f02722f0642d044a33658103069e43bb5dddba8b6f86f180219358ad4faef`다. 원본 로그, 실행별 구성과 dirty diff, 생성 USD는 IsaacSim16 로컬 `/tmp/pr35-optin.e8lQ3XS6`에 보존했다. 같은 장비의 담당 계정에서 읽을 수 있다.
