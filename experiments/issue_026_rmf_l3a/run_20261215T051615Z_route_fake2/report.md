# Fake 2대: 리프트별 차량 경로 구역 lane closure (CPU · 실제 RMF Schedule · Fake 주행 · Fake 장비)

가설: 차량 경로 lane 을 리프트별로 닫으면, lift_2 입출고 때는 charge 쪽 로봇이 계속 움직이고 lift_1 입출고 때는 전면 대기한다. 시나리오마다 새로 기동, 각 1회(n=1).

| 항목 (1회, wall s · 잠금 수락부터) | s1 | s2 | s3c | s4 |
|---|---|---|---|---|
| 입고 | car_2 → lift_2 | car_2 → lift_2 | car_2 → lift_2 | car_1 → lift_1 |
| 로봇 → 목적지 | robot2 → tool_rack_wait | robot1 → lift_2_wait | robot1 → waste_wait (출발 뒤 잠금) | robot2 → tool_rack_wait |
| 차량 완료 | 120.5 | 120.0 | 120.0 | 120.0 |
| 로봇 도착 | 41.0 | 177.5 | 188.5 | 161.0 |
| 차량 완료 전 로봇 이동 (m) | 14.68 | 0.0 | 0.08 | 0.0 |
| 차량 이동 중 rect 안 pose 표본 | 0 | 0 | 0 | 0 |
| 차량 route rect 까지 최소 거리 (m) | 8.0 | 24.58 | 23.5 | 9.34 |
| 판정 | PASS (계속 이동 · 도착) | PASS (대기 · 해제 뒤 도착) | PASS (대기 · rect 미진입 · 도착) | PASS (예상대로 전면 대기) |

- s3c: 요청 시 robot1 pose (-14.45, -7.7), route rect 까지 23.57 m. lane 이 닫히자 출발 직후에 멈췄다(우회 경로 없음). **rect 경계 가까이에서 멈추거나 우회하는 동작은 NOT TESTED** (우회로가 graph 에 없다).
- adapter closed (fake graph 번호): lift_2 = 60, 61, 64, 65, 68~73 / lift_1 = 20~25, 46, 47, 50, 51, 54~59. live graph 의 58/59 는 fake 의 60/61, live 의 18~23 · 44/45 는 fake 의 20~25 · 46/47 이다.
- 대기 중 adapter 는 `No path found` · `Unable to find a path` ERROR 를 반복 기록한다. DB `waits` 는 4건 모두 비어 있다 (대기는 RMF 안에서 일어나 관제 대기 기록에 남지 않는다).
- 종료(SIGINT) 때 `Connection lost` 4건, s2 의 control_node `RCLError: context is not valid` traceback 1건(exit 1)이 있다. 모두 SIGINT 뒤에 발생했다.

## rect 커버리지 (차량 경로선 ± 1.28 m = 차폭 2.06/2 + 0.25)

`coverage.py` → `coverage-results.log` (live graph). band 안에 들어오는 lane 구간은 모두 rect 안이다.

| 경로 | lane (live) | band 안 구간 | rect 안 |
|---|---|---|---|
| lift_1 | 18 | x -2.95..-0.14, y 0 | 100% |
| lift_1 | 20 | x -1.70..-0.08, y -1.80..-0.09 | 100% |
| lift_1 | 22 | x 0, y -3.51..-0.20 | 100% |
| lift_2 | 58 | x 8.06..10.86, y 0 | 100% |

- lane 44 는 band 밖이지만 lift_1 rect 에 걸려 같이 닫힌다.
- **rect 는 차량 경로 전체를 덮지 않는다.** lane 과 겹치는 곳만 덮으므로, lane 밖 band 에 있는 로봇은 rect 검사에 걸리지 않는다.
- 경로선은 `equipment_link.py` 의 waypoint · 반경 5 m 호를 쓴 기하 계산이며 실제 차량 궤적은 측정하지 않았다.

## 조건 · 재현 · 한계

- 호스트 jeong · `feat-26-l3a-route` `de10930` (clean, base `2cada84`) · Docker `repair-rmf:jazzy` (9b04c567fa22) `--network none` · adapter fddb94b · ROS_DOMAIN_ID 31 · 차량 이동 120 s · Fake 주행 0.8 m/s · 2026-12-15 05:16~05:30 UTC · exit 0 · Docker colcon 12 packages PASS · `./test.sh` 205 passed.
- 첫 실행(`~/rmf_1215/l3a_route_20261215T050231Z/`)은 probe 의 구역 이름 오타(`vehicle_route_lift_2`)로 4개 모두 `KeyError`, 판정 없음. probe 만 고쳐 다시 실행했다.
- `lane_lift_2.rect` 는 처음 정한 [11.5, 3.5, 14.9, 8.0] 이 `lift_2_wait` (13.93, 3.64)를 포함해 `test_zones_and_routes` 가 실패하여 ymin 3.8 로 바꿨다.
- 재현: 빈 폴더에 adapter(`git archive fddb94b`) · `inside.sh` · `probe.py` 를 두고 `docker run --rm --network none -e ROS_DOMAIN_ID=31 -v <repo>:/repo:ro -v <폴더>:/work --entrypoint bash repair-rmf:jazzy /work/inside.sh`.
- NOT TESTED: Isaac, 네이티브 colcon, 차량 출고(exit), 두 차량 동시 명령, 로봇이 rect 근처에서 이동 중일 때의 잠금 거절, 웹 · GUI 화면, 반복 시행.
- 긴 로그 · DB · graph 는 jeong 로컬 `~/rmf_1215/l3a_route_20261215T051615Z/` (공유되지 않음).

## 재실행: #69 rebase 뒤 s1 · s3c (각 1회)

#69 가 `repair_common/config/` (`locations.yaml` · `inventory.yaml`)를 바꿔 `5dbce9b` (clean) 에서 다시 실행했다. 조건은 위와 같다 (ROS_DOMAIN_ID 31, `MODES="s1 s3c"`, 2026-12-15 05:39 UTC 종료, exit 0, colcon 12 packages PASS). s2 · s4 는 다시 실행하지 않았다.

| 항목 | s1 | s3c |
|---|---|---|
| 차량 완료 / 로봇 도착 (s) | 120.0 / 41.0 | 120.0 / 188.0 |
| 차량 완료 전 로봇 이동 (m) | 14.68 | 0.0 |
| rect 안 pose 표본 | 0 | 0 |
| 판정 | PASS | PASS |

증거: `rerun-5dbce9b-results.log` · `rerun-5dbce9b-s{1,3c}-key.log`. 긴 로그 · pose 는 jeong 로컬 `~/rmf_1215/l3a_route_20261215T053213Z/`.
