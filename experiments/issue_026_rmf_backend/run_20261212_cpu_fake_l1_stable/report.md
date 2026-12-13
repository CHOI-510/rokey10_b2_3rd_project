# L1 안정화 CPU/Fake 회귀 (2026-12-12, 이슈 #26)

목적: 최신 main 반영 전후의 FSM 회귀와 L1 수정(odom freshness · clock · 정지 판정 · 늦은 응답)의 확인.
Fake 이므로 Isaac · Nav2 · 좌표 · 물리 정지의 근거가 아니다.

## 결과

| 검사 | main 반영 전 (aadd520) | 반영 후 (4a98ec0) | L1 수정 후 (cc986ca) |
|---|---|---|---|
| ./test.sh 단위 | 117 passed | 117 passed | 122 passed |
| RMF 미설치 smoke (fsm, Fake) | T001 SUCCESS | T001 SUCCESS | T001 SUCCESS |
| fsm · rmf 백엔드 E2E | 이번에는 미실행 | 8/8 PASS | 8/8 PASS |

repair_rmf 쪽(sim time E2E, PoC 1 E2E 5/5, 단위 19, L1 도구)은 해당 저장소 docs/NEXT_STEPS.md.

## 재현

    ./test.sh
    REPAIR_SMOKE_DIR=<dir> ./test.sh --smoke      # source ROS · install 후
    <repair_rmf>/scripts/verify_control_backend.sh <이 checkout> <dir>

원본 로그는 실행 PC 의 runtime/night/ 에만 있다 (Git 제외).

## 미검증

Isaac 이동 · 취소, rmf 백엔드의 작업 전체 사이클 · 작업 취소 E2E · 다중 로봇 · RMF/관제 재시작,
odom 정지 임계(0.02 m/s · 0.05 rad/s)의 실제 잡음 적합성.
