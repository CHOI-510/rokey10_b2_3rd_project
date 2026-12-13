# Issue #26 관제 move_backend (fsm · rmf) 검증

목적: RMF 백엔드를 추가해도 기본 fsm 이 그대로이고, Fake robot1 이 RMF 경유로 이동 · 정지하는지 확인.

| Run | 조건 | 결과 |
|---|---|---|
| bb1cec82 | ./test.sh (mock) | PASS · 111개 |
| f43eb069 | RMF 없는 호스트, fsm, Fake 4대 smoke | PASS · T001 SUCCESS |
| 4cb77d94 | 컨테이너 --network none, RMF 2.7.2, Fake robot1 | PASS · fsm · rmf 각 소환 · 복귀 · estop · 재개 |

주의: metadata.json 의 ros_domain_id 136 은 기록 도구를 실행한 셸의 값이다. f43eb069 와 4cb77d94 의 실제 명령은 scripts/env_poc.sh 로 도메인 141 · LOCALHOST 에서 실행했다(bb1cec82 는 ROS 미기동).
실행 당시 작업 트리는 커밋 전(dirty)이다. Wall time, Fake 위치이며 물리 · Isaac · 실주행 측정이 아니다.

한계 · NOT TESTED: rmf 작업 전체 사이클, 다중 로봇, 장비 fake 동시 실행, 작업 취소 E2E, RMF 프로세스 중단, 경로 중간 잠긴 구역의 실제 경로.

Run 보고서가 가리키는 logs/ 는 Git 제외라 검증한 PC 에만 있다.

재현: repair_rmf 저장소의 `scripts/verify_control_backend.sh <이 checkout> <결과 디렉터리>`.

## A01 통합 후보 비교 · 2026-12-13

- 같은 CPU 진입점에서 기준 4bd9bc1은 145건, D10/identity 7e71bdb와 D7/D11 통합 코드 3c3103f는 각각 157건 통과했다. 최종 후보의 Jazzy 기본 FSM Fake 정비 1사이클도 T001 SUCCESS를 관측했다.
- 실제 Open-RMF dispatcher와 Fake 장비 11건 및 SQLite 대조 11건 통과. D7/D11의 고정 QA fixture 13건 통과. 먼저 수행한 네이티브 실행 2건의 메시지·그래프 경로 실패도 보존했다.
- 별도 repair_rmf f04d7ec와의 Phase C 재검증은 이동·E-stop·재개·재시작 뒤 정지 증거 및 요청 재개까지 통과하고, 원장 밖 재전송의 REFUSED를 관측하지 못해 전체 실패했다. 해당 실행에서 다중 로봇 시험은 미실행이다.
- 기준이 다른 과거 결과의 Isaac/실물 항목으로 확대 판정하지 않는다. 이번 증거와 조건은 [A01 인계](../../HANDOFF.md) 및 [A01 Run 기록](../issue_026_a01/)에 있다.

## A01 6fdbeda 재개 비교

Phase C 기존 `882e90fb`와 원본 verifier 단독 재시험 `bf097355`는 같은 `f04d7ec`를 사용했다. 기존에는 관제 선행 취소 뒤 REFUSED 대기에서 종료했다. 단독 재시험에서는 adapter가 먼저 거절해 종결 및 후속 동작이 통과했다. 통합 초기 `6abfa41b`, `ea14a00c` 및 단독 `49579d04`에서 `underway`를 요구한 검사도 빠른 취소를 놓쳤다. `11fadfd3`은 새 booking 시작 시각으로 취소 업데이트를 구별했고, 재전송·외부 ID, MoveTo 미발행, 후속 정상 소환, 구역 잠금, Core 재기동 격리 및 수동 해제를 확인했다. 이전 기록에서 미실행인 다중 로봇은 `7ec5422f`에서 순차 도착, 우회 Direct 취소, E-stop을 확인했다.

이전 통합 `3c3103f`와 선택 이식 `de7d3ec`의 검증 범위는 같지 않다. 새 admission 서비스 생성 후 Jazzy CPU는 161건, 기존 D10 dispatcher 11개 시나리오·SQLite 11건, 기존 D7/D11 QA 13건이 통과했다. R2 원본은 별도 계약이며, A02 커밋은 A01 구역 잠금 객체를 거절했다. 조건 및 실패별 원인은 [A01 재개 보고서](../../docs/rmf_a01_resume.md)와 [실행 기록](../issue_026_a01_resume/)에 있다.

원인 통제 비교에서 같은 0.5초의 계측 지연을 적용했다. `277a7beb`에서 관제가 먼저 취소했지만 원본 verifier는 REFUSED timeout으로 실패했다. `14c322f7`에서 같은 선행 취소를 수정 verifier가 확인했다. 이 계측은 임시 adapter 복사본에만 적용했다.

최종 전체 검증 `c700c3c4`는 통과했다. A02 후속 `6ab726f` cross-run `81c7eb8a`에서 A01 v6의 복원 구역 객체가 lane 1 ACK에 반영됐고 고아 Action 정지·재전송 없음·수동 해제 후 정상 소환이 통과했다. `3ef4768e`는 같은 후보의 이전 세션 wire 차단과 현재 예약 허용을 A01 v6 SQLite에서 확인했다. A03 후속 `50781f7`의 열린 wire 재현은 이번 종료 ID 검증의 범위와 별개이며 통합 보류 근거에 포함했다.

## 월요일 후보 비교

기존 A03 관측에서는 Core 재시작 뒤 열린 wire가 추가 MoveTo 수락 1회를 만들었다. 이번 후보는 같은 세션에서 원본 및 변경 본문, Core 재시작 뒤 원본을 별도로 관측한다. RMF API의 큐 접수와 adapter의 MoveTo 승인 여부를 분리해 기록한다. 별도 구역의 Fake Action 중첩은 수락 시각과 결과 시각 교집합이며, 실제 공유 통로의 안전 거리를 측정한 값이 아니다. [통합 및 브랜치 보고서](../../docs/rmf_monday_integration.md)
