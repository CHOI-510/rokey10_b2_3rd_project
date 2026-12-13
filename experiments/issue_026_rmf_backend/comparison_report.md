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
