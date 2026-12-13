# L3 Equipment Executor 검증 보고서

## 목적과 조건

Phase C는 관제 이동과 RMF 소유권 게이트를 검증했고 D10 자동 배정, Compose 및 장비 실행은 본체 미구현이었다. 이번에는 별도 Fake 관제 요청에서 Task를 등록하고, 실제 Open-RMF dispatcher가 배정한 Compose의 Custom Action을 장비 계층까지 전달했다. 기준은 협동3 원격 `4bd9bc195262c7e99df352f561a054017c4489a4`, Phase C 문서의 adapter 기준은 `65098e4`다. Fake graph와 fleet 설정은 해당 저장소의 `3cada25`에 있는 D10 fixture를 사용했다.

기존 `TaskManager`, 장비 명령 인터락과 SQLite 기록을 사용했다. 장비 완료와 RMF 완료를 모두 관측한 경우에만 SUCCESS를 기록한다. 실패, 오프라인, 시간 초과는 관제 Task의 FAILED와 구체적인 원인으로 남기며 취소는 CANCELED로 남긴다. 장비 응답이 누락되면 RMF 취소 후에도 장비 구역 잠금을 유지한다. 장비를 실행한 케이스에서 IN_PROGRESS와 구역 잠금을 관측했고, 실행 횟수와 장비 DB 행 수 및 관제 Task의 종결을 대조했다.

## 시나리오 결과

**PASS** · CPU 회귀 150개, Open-RMF + Fake 장비 E2E 8개. 각 시나리오는 1회이며 시간은 요청 직전부터 단조 증가 벽시계로 측정했다. 같은 기준으로 기록한 초 단위 값이며 타임아웃은 TIMEOUT으로 표시했다. 장비 정지 미확인 잠금은 SQLite와 메모리 양쪽에서 확인했다.

| 시나리오 | 관제 단계 | RMF 종결 | 실행 횟수 | IN_PROGRESS 도달 (s) | 종결 (s) | 종결 시 장비 잠금 |
|---|---|---|---:|---:|---:|---|
| complete | COMPLETE | completed | 1 | 2.378 | 2.683 | 없음 |
| failure | FAILED | canceled | 1 | 2.312 | 2.629 | 없음 |
| delayed | COMPLETE | completed | 1 | 2.243 | 2.918 | 없음 |
| offline | OFFLINE | canceled | 0 | N/A | 2.414 | 없음 |
| missing | TIMEOUT | canceled | 1 | 2.359 | 3.400 | 유지 |
| redelivery | COMPLETE | completed | 1 | 2.321 | 2.646 | 없음 |
| cancel | CANCELED | canceled | 1 | 2.238 | 2.260 | 없음 |
| duplicate_completion | COMPLETE | completed | 1 | 2.337 | 2.662 | 없음 |

## 비교 및 실행 증거

| 실행 | 결과 | Run ID |
|---|---|---|
| 초기 E2E, 장비 실패 후 로거 예외 | FAIL | [run_20261212T161417007491Z_jeong_d10_live_f26028e3](experiments/issue_026_rmf_backend/run_20261212T161417007491Z_jeong_d10_live_f26028e3/report.md) |
| 최종 E2E, 관제 EventLog 적용 | PASS | [run_20261212T161615933476Z_jeong_d10_live_308588ed](experiments/issue_026_rmf_backend/run_20261212T161615933476Z_jeong_d10_live_308588ed/report.md) |
| 최종 CPU 회귀 | PASS | [run_20261212T161634856385Z_jeong_d10_regression_4fb758ce](experiments/issue_026_rmf_backend/run_20261212T161634856385Z_jeong_d10_regression_4fb758ce/report.md) |
| 초기 CPU 회귀 | PASS | [run_20261212T161452757747Z_jeong_d10_regression_d04be5ad](experiments/issue_026_rmf_backend/run_20261212T161452757747Z_jeong_d10_regression_d04be5ad/report.md) |

초기 E2E의 실패를 보존했다. 같은 이미지, 장비 동작, 시나리오와 격리 설정을 유지하고 ROS 이벤트를 기존 관제 `EventLog`로 연결했다. 최종 실행은 dispatcher, traffic schedule, EasyFullControl과 장비 실행기 스레드를 사용했다. 이미지 태그는 `repair-rmf:jazzy`, 로컬 이미지 ID 접두사는 `9b04c567fa22`다.

## 범위와 한계

- **PARTIAL** · D10 Fake 통합. 지원 범위는 독립 Fake fleet 및 단일 Task 단위 실행기다. 같은 Task의 재전달과 중복 완료는 동일 실행 내에서 검증했다.
- **BLOCKED** · 기존 관제 `WorkRequest` 및 외부 `repair_rmf` 본체 adapter 연동에는 별도의 본체 변경이 필요하다. `repair_interfaces` 및 외부 저장소는 수정하지 않았다.
- **NOT TESTED** · 기존 ROS FSM 전체 smoke, 재시작을 넘는 작업 중복 제거, 동시 장비 작업, 실장비, GPU, Isaac Sim, 로봇·팔 이동. 실측 위치·시간, 시뮬레이션 시간, 장비 센서 및 실물 정지 시간은 N/A. 스크린샷은 없다.

[HANDOFF.md](HANDOFF.md)의 명령으로 재현한다.
