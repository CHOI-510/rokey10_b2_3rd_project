# RMF 요청 원장 · 장비 잠금 복구 CPU/Fake 회귀 (2026-12-12, 이슈 #26)

| 검사 | 결과 |
|---|---|
| ./test.sh | 145 passed |
| RMF 미설치 fsm smoke | T001 PASS |
| fsm · rmf 백엔드 E2E / 두 대 | 8/8 · 4/4 PASS |
| 실제 RMF: 관제 SIGKILL · 같은 id 재전송 · RMF+관제 재시작 · 수동 해제 | PASS |

상세 · 한계: repair_rmf `agent/l23-integration` docs/l3_recovery/REPORT.md. Isaac · 실장비 NOT TESTED.
