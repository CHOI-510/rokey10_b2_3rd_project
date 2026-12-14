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

### 2026-12-14 L1 머지 후보 후속 검증

이전 Fake 기준에 Common 18개 목적지와 런처 격리 검증을 추가했다. 장비 대기 중 E-stop 경합은 수정 전 요청 1건, 수정 후 0건이었다. 이전 GPU 충전소 결과를 보존했으며 배포 후보의 Headless GPU 재검증은 PENDING이다. [비교 근거와 재현](run_20261214_l1_merge_candidate/report.md)

RTX 2060 최종 인수 시험은 충전소 취소·복귀 PASS, 18개 목적지 실제 도착 12/18로 최종 FAIL이다. 공통 DDS 실패 비교와 목적지별 결과를 기록했다. [run_20261214_rtx2060_cS2yil1o](./run_20261214_rtx2060_cS2yil1o/report.md)
