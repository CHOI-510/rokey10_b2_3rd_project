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

## 2026-12-14 CPU 제품 통합 재검증

| 실행 | 조건 및 결과 |
|---|---|
| `run_20261214T020426540959Z_jeong_l2-safety-cpu_5b218435` | C_QA 변경을 먼저 적용하고 원본 Adapter로 실행. 기본 Fake 및 이동 중 재계획 PASS, 중심 거리 2.418 m. 과거 승인 만료가 이 조합에서 반복되지는 않았다. |
| `run_20261214T020953687842Z_jeong_l2-approved-replan_bbfb4605` | 만료 전송 차단을 추가한 Adapter. 회귀 5 PASS, 양방향 2.402 m 및 이동 중 재계획 2.405 m PASS. 장시간 Action 종결 지연 시험은 재협상 뒤 종결 대기에서 timeout. |
| `run_20261214T021632351157Z_jeong_control-safety-overlay_0a9f7a18` | 기존 RMF 컨테이너 빌드 재사용. 예약·중복·늦은 Action·Recorder 42 PASS. |
| `run_20261214T022118230883Z_jeong_l1-yaw-restored_d864ead9` | 공식 L1 Adapter와 Common yaw. Fake 18곳·E-stop·복귀 및 기본 관제 PASS. Fake 정차 1.5 s 동안 drift 0.0 m. |

L1 제품 런처 첫 실행의 구문 오류와 두 번째 실행의 yaw 누락은 수정했다. 각 실행의 원본과 명령은 호스트 로컬 `/tmp/rokey-b2-runs`에 있다. 위 거리와 드리프트는 Fake pose 관측값이며 물리 계측값은 N/A다.
