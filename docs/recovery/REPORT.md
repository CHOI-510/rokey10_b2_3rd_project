# D7 · D11 관제 복구 수정 및 재검증

**PARTIAL**. 수정 코드 기준 `c317c7b2bf04ac820e53cd6166998505479118d8`. 관제 기준 D10 `2c6c5fe8e7dc26b528832b9836157f698d6461da`와 기존 repair_rmf QA `651d90f5977a8525724dddfd9176233bb279bfe1`을 사용했다. 협동3의 전용 브랜치에 관제·DB 수정과 회귀 테스트를 기록했다.

| 검증 | 수정 전 | 수정 후 |
|---|---|---|
| D7 Offline, 이전 이동 정지 미확인 없음 | PASS | PASS. robot2 이동 및 예약 보존 |
| D7 Offline, 정지 미확인 transit 유지 | FAIL | SAFE_HOLD. 출발 차단 유지 |
| D11 01 접수, 02 Booking 생성, 03 executor 전달 | PASS 3건 | PASS 3건. 03에서 활성 목표가 남아 있으면 해제 금지 |
| D11 04 장비 실행 중 | FAIL | PASS. 활성 목표 취소 요청, 종결 상태 확인, 중복 명령 0건, 장비 위치 미확인으로 잠금 유지 |
| D11 05 작업 완료 직후 | FAIL | PASS. 성공 기록을 커밋한 뒤 메모리에 성공을 표시한다. 커밋 전 물리적 완료만 발생하면 PARTIAL |
| D11 06 DB 반영 직후 | FAIL | PASS. 성공 결과 유지, 기동 시 완료 Booking·정지·최신 Fake pose가 일치할 때 목적지 복원 |
| D11 07 Booking 해제 직전 | FAIL | PASS. 같은 Booking의 완료 및 목적지 pose를 확인한 후 원장을 `completed`로 해제 |
| 추가 검사 | 미실행 | 반복 기동·중복/상충 종결, DB/Booking·pose 불일치, 합성 분리 경로, 성공 커밋 이전 경계 확인 |

기존 9개 시나리오와 추가 4개를 수정 후 하네스로 실행했다. pytest 13/13 통과의 판정은 **10 PASS · 3 SAFE_HOLD**이며, 기존 관제·DB·소유권 회귀는 **142 PASS**다. SAFE_HOLD 세 건은 정지 미확인 transit, DB/Booking 또는 pose 불일치, 성공의 영속 기록이 없는 작업이다. 기존 QA 파일을 그대로 고정해서 수정 코드에도 실행했으며 결과는 1 PASS · 8 FAIL이다. 일곱 장애 시나리오는 공통 훅이 “DB 함수 진입 전에 메모리에서 SUCCESS”를 기대해 실패했고, 나머지 실패 한 건은 정지 미확인인 robot1을 우회해 robot2가 출발하기를 기대했다. 새 하네스는 커밋 전·후를 별도로 검증하며 기존 증거와 실패 로그를 보존했다. [실행 메타데이터](evidence/metadata.json)

## D7 출발 차단 근거

`Reservations.start_transit`는 다른 로봇이나 복구·재실행 격리 토큰이 transit 집합에 있거나, 장소 또는 사각형으로 정의한 주행 구역에 장비 잠금이 있으면 거절한다. Offline 표시는 그 자체로 transit을 잡거나 풀지 않는다. 정지가 확인되지 않은 기존 요청이 집합에 남는 것이 이 재현의 직접 원인이다. 목적지 예약은 장소 단위이고 계획된 이동 Lane 전체를 증명하지 못한다. 별도 저장소의 adapter에는 동시 이동을 기본 차단하는 추가 가드가 있다.

D10 그래프는 `charge_A ↔ service ↔ charge_B` 연결 통로다. 기존 두 로봇 Fake 그래프는 Lane을 공유하지 않는 두 직선이고 중심선 거리는 합성 좌표상 3 m다. robot1이 자기 위치 예약을 유지한 채 Offline이고 미확인 transit이 없으면 robot2가 별도 직선에서 도착했다. robot1에 정지 미확인 transit을 설정하자 같은 합성 그래프에서도 출발을 차단했다. 실제 안전 범위는 실측 지도·로봇 외형과 정지 여유·최신 점유 범위·확정된 RMF 계획 경로·공유 장비 구역을 함께 비교해야 입증할 수 있다. 이 실행의 Fake 그래프는 그 증거로 사용하지 않는다. [독립 경로](evidence/synthetic_independent_routes.json) · [SAFE_HOLD](evidence/d7_shared_transit.json)

## 한계와 안전 종료

- 작업 수준의 성공 커밋 이전에는 완료된 RMF 이동만으로 정비 작업 성공을 추론할 수 없다. 그 시점의 미완료 정리 규칙은 유지된다. 현장과 DB 사이의 원자적 완료 확인은 BLOCKED다.
- 장비 재접속 검증은 저장된 동선 잠금과 전용 장비 목표 상태를 대상으로 한다. 기존 목표 UUID나 물리 위치의 복원, 잠금 기록이 없는 장비의 재시작 복구, D10 standalone Fake executor의 프로세스 간 활성 Booking 복구는 BLOCKED다.
- 시작 위치 복원은 원장에 남은 최신 완료 Booking과 일치하는 pose에 한정된다. 증거가 없을 때는 완료 목적지를 관제 위치로 확정하지 않는다. 실제 ROS/DDS 통신, 실장비, GPU 및 Isaac은 검증 범위 밖이다.
- 테스트는 ROS 노드나 공용 프로세스를 띄우지 않은 CPU/Fake 객체 검사다. 모든 테스트 컨테이너는 네트워크 없이 실행했고 종료 후 정리됐다. [재현과 인계](HANDOFF.md)
