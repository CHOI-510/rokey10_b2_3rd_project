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
