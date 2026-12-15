# #26 L3-B Fake 2대 — RMF Dispatcher 입찰 배정

## 목적
`allocator:=rmf_bid` 에서 RMF 가 고른 로봇으로 작업이 끝까지 가는지, 작업 중인 로봇이 빠지는지, `own` 이 그대로인지 확인.

## 조건
호스트 jeong · `feat-26-rmf-l3b` `7c3fffd` (clean) · Docker `repair-rmf:jazzy` `--network none` · adapter `82793bb` (main pin `fddb94b` + L3-B) · ROS_DOMAIN_ID 41 · Fake robot1 · robot2 (둘 다 gripper) · 2026-12-15 05:02~05:11 UTC · exit 0 · wall 시간.

## 결과
| 항목 | 표본 | 결과 |
|---|---|---|
| rmf_bid 완주 driver → lift_1 | 1 | PASS · RMF 가 robot2 배정 · SUCCESS · 요청부터 완주까지 161.8 s |
| 바쁜 로봇 제외 (앞 배정 확정 뒤 새 요청) | 1 | PASS · robot2 → 새 요청은 robot1 |
| 바쁜 로봇 제외 (0.5 s 간격 2건) | 1 | PASS · robot2 · robot1 |
| 배정 직후(첫 이동 중) 취소 → 복귀 · 대기 | 14 | PASS · 모두 CANCELED · 로봇 대기 복귀 |
| 경쟁 조건 `not_owned_by_control` 거부 (반복 10회 포함 dispatch 15건) | 15 | **0건** |
| 배정 시간 (접수 → 배정, `bid_assign.csv`) | 15 | 1.79 ~ 4.11 s (4.11 s 는 0.5 s 간격의 두 번째 · 앞 입찰 대기 포함) |
| own 폴백 · 입찰 실패 · 정지 미확인 | 15 | 0건 |
| own 회귀 driver → lift_1 | 1 | PASS · robot1 · SUCCESS · 167.6 s |

`results.log` 의 `assign_s` 는 이름과 달리 요청부터 완주까지의 시간이다 (kit 는 이 실행 뒤 `total_s` 로 고침).
완주 시간 두 값은 로봇이 다르고 n=1 이라 배정 방식 비교로 쓰지 않는다.
두 모드의 `Connection lost` ERROR 1건씩은 종료 중(close code 1012) 로그다.

## 한계 · NOT TESTED
- 경쟁 조건 0건은 `bidding_time_window` 2.0 s 조건의 값이다. 관제가 booking 을 기록할 여유가 그만큼 있다. 더 짧은 창은 NOT TESTED.
- 두 로봇이 모두 바쁠 때의 세 번째 요청, 실제 RMF 에서의 입찰 시간 초과 · 바쁜 로봇 배정 폴백 (단위 시험만), 관제 재시작: NOT TESTED.
- ⚠️ `rmf_bid` 는 품목의 `requires` 를 보지 않는다. 흡착 로봇(robot3 · robot4)에 그리퍼 품목이 배정될 수 있다. 4대에서 켜기 전에 해결 필요 (기본값 own 이라 시연 영향 없음).
- Isaac · 실주행: NOT TESTED.

## 재현
`experiments/issue_026_rmf_l3b/kit/README.md`
