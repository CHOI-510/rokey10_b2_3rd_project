# L2/L3 본체 통합 CPU/Fake 회귀 (2026-12-12, 이슈 #26)

목적: RMF 요청 원장(C2)과 동시 transit 1대 · 다중 로봇 adapter(C3) 확인. Fake 이며 Isaac · 물리 정지의 근거가 아니다.

| 검사 | 결과 |
|---|---|
| ./test.sh | 132 passed |
| RMF 미설치 fsm smoke | T001 PASS |
| fsm · rmf 백엔드 E2E | 8/8 PASS |
| RMF 이동 중 관제 SIGKILL → 재시작 | 4/4 PASS (고아 작업 취소, 정지 확인 뒤에만 새 요청) |
| 두 대 (서로 떨어진 직선) | 4/4 PASS (동시 goal 0, 직접 RMF 요청은 adapter 가 취소) |

재현: `<repair_rmf l23>/scripts/verify_control_backend.sh <이 checkout> <dir>`

미검증: 교차 · 병목(L2 FAIL), 작업 전체 사이클의 rmf 주행, RMF core 재시작, 전원 차단 시 DB, Isaac.
