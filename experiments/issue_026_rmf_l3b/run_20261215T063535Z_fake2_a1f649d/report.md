# #26 L3-B Fake 2대 회귀 — 최신 main(#72 포함) 병합본

호스트 jeong · `feat-26-rmf-l3b` `24fea7d` (clean · origin/main `a1f649d` 위 rebase 병합본, #72 `rmf_timeout_sec` launch 인자 포함) · Docker `repair-rmf:jazzy` `--network none` · adapter `82793bb` · ROS_DOMAIN_ID 41 · wall 시간 · exit 0.
두 로봇 모두 gripper. 비교 대상은 `run_20261215T062301Z_fake2_main124e9e6`(main `124e9e6`).

| 항목 | 표본 | 결과 (이전 병합본 → 이번) |
|---|---|---|
| rmf_bid 완주 driver → lift_1 | 1 | PASS → PASS (163.9 s → 161.4 s, robot2) |
| 바쁜 로봇 제외 (배정 뒤 · 0.5 s 간격) | 각 1 | PASS → PASS (robot2 · robot1) |
| 첫 이동 중 취소 → 복귀 · 대기 | 10 | 10/10 → 10/10 |
| `not_owned_by_control` 거부 (dispatch 15건) | 15 | 0 → 0 |
| own 폴백 · 입찰 실패 · 정지 미확인 | 15 | 0 → 0 |
| own 회귀 | 1 | PASS → PASS (169.8 s → 166.8 s, robot1) |

## 별도 관찰
`control_node` 종료(SIGINT) 중 rclpy `RCLError: the given context is not valid` Traceback 이 이전 병합본 실행에서는 `rmf_bid` 로그에, 이번에는 **`own` 로그**(`own-rmf-control.log`)에 1건씩 나왔다. 시나리오가 모두 끝난 뒤이고 판정에는 영향이 없다. `own` 에서도 나므로 `rmf_bid` 와 무관한 종료 경쟁으로 보이나, 원인 조사는 하지 않았다(NOT INVESTIGATED).

## NOT TESTED
4대 구성, 흡착 품목(`stock_box_*`)의 입찰, 실제 RMF 입찰 시간 초과 폴백, 관제 재시작, Isaac.

## 재현
`experiments/issue_026_rmf_l3b/kit/README.md`
