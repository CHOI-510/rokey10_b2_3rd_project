# Fake 2대: L3-A 장비 구역 lane closure (CPU · 실제 RMF Schedule · Fake 주행 · Fake 장비)

가설: `zone_lanes:=true` 면 다른 로봇이 RMF 이동 중이어도 구역 잠금이 수락되고, 잠긴 구역으로 가는 로봇은 장비 작업이 끝날 때까지 기다린다. `false` 면 #55 동작(잠금 거절)이 남는다. 각 1회(n=1).

| 관측 (wall s) | on | off (비교군) |
|---|---|---|
| s1 robot2 이동 중 차량 1 → lift_1 잠금 | 수락 | 거절 (robot2 RMF 이동 중) |
| s1 robot2 도착 | 40.5 | 41.3 |
| s2 차량 1 → parking_1 완료 | 20.0 | NOT RUN |
| s2 robot1 lift_1_park_1 도착 | 63.0 | NOT RUN |

- PASS: on s1 (`lock_accepted=true` · `robot2_arrived=true`).
- PASS: on s2 (`robot1_arrive_s 63.0 > car_done_s 20.0`, DB waits 에 robot1 · lift_1_park_1 · `car_1 이동 중 · 정비구역 1 진입로` · 약 20.0 s 뒤 acquired).
- PASS: off s1 (#55 동작: 잠금 거절, 차량은 parking_1 유지).
- on 의 `ZONE_LANES` 는 lane 8개(50, 51, 54~59) 닫힘 → 해제를 2회 기록했다. off-key.log 는 비어 있다.
- 두 모드의 rmf-control 로그에 `[ERROR] Connection lost` (close code 1012, Service restart)가 각 1건 있다.
- NOT TESTED: Isaac 실주행, 실제 장비 · 차량 이동(`FAKE_ONLY`), 잠금 시점에 닫히는 lane 위를 주행 중인 로봇, E-stop · 취소, `LANE_ACK` 실패 경로, 반복 시행.
- 도착 시간은 Fake 직선 주행 기준이라 실주행 성능이 아니다.

조건: 호스트 jeong · 브랜치 `exp-26-l3a-fake` `9b95311` (clean) · Docker `repair-rmf:jazzy` (9b04c567fa22) `--network none` · adapter `fddb94b` · ROS_DOMAIN_ID 87 · 차량 이동 20 s · 2026-12-15 03:55~03:59 UTC · exit 0.

재현: `experiments/issue_026_rmf_l3a/kit/README.md` (결과 폴더에 adapter · `inside.sh` · `probe.py` 를 두고 Docker 명령 실행). 이번에는 셸에 docker 그룹이 반영되지 않아 `sg docker -c "..."` 로 감싸 실행했다.

증거: `results.log` · `on-key.log` · `off-key.log`. 긴 로그 · DB · graph 는 jeong 로컬 `~/rmf_1215/l3a_fake_20261215T035518Z/` (약 1.1M, 공유되지 않음).

## 시나리오 3: 잠금 요청 위치에 따른 거절 · 허용 (`zone_lanes:=true` · 각 1회)

robot1 은 `charge_A` → `lift_1_wait` (2.93, 2.8), 이동 중에 `car_1 enter lift_1` 을 요청했다 (`lane_lift_1.rect` [1.0, 3.5, 4.8, 8.0]). probe 는 CLI 가 아니라 같은 Service `/equipment/command` 를 직접 호출했다. 3a · 3b 는 각각 새로 기동했다.

| 항목 (1회) | s3a: rect+1.5 m 안 | s3b: rect+1.5 m 밖 |
|---|---|---|
| 요청 시 robot1 pose | (2.69, 2.07) | (-14.45, -7.7) |
| 잠금 | 거절 (이동 중 · 구역 근처) | 수락 |
| adapter `closed` | 빈 목록만 | [50, 51, 54, 55, 56, 57, 58, 59] (약 90 s 뒤 해제) |
| 요청 뒤 pose 중 rect 안 표본 | 0 / 26 | 0 / 907 |
| robot1 도착 (wall s) | 41.7 | 42.0 (차량 이동 중, lane 닫힌 상태) |
| 판정 | PASS | 수락 PASS / 재계획 회피 NOT TESTED (경로가 rect를 지나지 않음) |

- **NOT TESTED: RMF 재계획으로 rect 를 피하는 동작.** `lift_1_wait` 로 가는 경로(lane 48 → 53)는 닫힌 lane 을 쓰지 않고 rect 에 닿지 않는다 (robot1 max y 2.8 < 3.5). 닫힌 lane 은 모두 구역 안 장소(park · tray)로 끝나므로, s3b 의 rect 미진입은 lane closure 가 없어도 같았을 결과다.
- kit 와 다른 조건: 차량 이동 90 s (`s3-inside.sh`, robot1 도착 때까지 lane 을 닫아 두려고), Fake 주행 0.8 m/s 기본값. HEAD `0af4ebc` (코드는 `9b95311` 과 같음), 2026-12-15 04:23~04:27 UTC, exit 0, Docker colcon 12 packages PASS.
- 재현: 빈 폴더에 adapter 와 `s3-inside.sh`(→ `inside.sh`) · `s3-probe.py`(→ `probe.py`)를 두고 kit README 의 Docker 명령 실행.
- 증거: `s3-results.log` · `s3{a,b}-key.log` · `s3{a,b}-pose.csv`. 긴 로그 · DB 는 jeong 로컬 `~/rmf_1215/l3a_s3_20261215T042316Z/` (약 1.1M, 공유되지 않음).

## 시나리오 3c: 재계획 회피 · 실행하지 않음 (NOT TESTED)

**현재 graph 에서는 lane closure 가 경로를 바꿀 일이 없다.**

- `vehicle_entrance` 는 `rect` 가 없어 매핑된 lane 이 0개다.
- `lane_lift_1`(50, 51, 54~59) · `lane_lift_2`(68~73)의 lane 을 지나는 최단 경로는 출발이나 목적지가 구역 안 지점일 때뿐이다. 둘 다 구역 밖인 쌍은 0개다.
- 점검: `python3 s3c-path-check.py <결과>/on-graph` (이번 3a · 3b 와 같은 `fake` graph) → `s3c-results.log`. `origin/main` `41d4cb8` 은 `locations.yaml` 의 위치 · 구역 rect 를 바꾸지 않았다 (diff 확인).
