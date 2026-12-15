# #26 L3-B Fake 2대 회귀 — 최신 main(#69 · #70 포함) 병합본

호스트 jeong · `feat-26-rmf-l3b` `25ad3cc` (clean · origin/main `124e9e6` 위 rebase 병합본) · Docker `repair-rmf:jazzy` `--network none` · adapter `82793bb` · ROS_DOMAIN_ID 41 · wall 시간 · exit 0.
앞선 `run_20261215T052209Z_fake2`(rebase 전 main `2cada84`) 와 같은 kit · 조건. 두 로봇 모두 gripper.

| 항목 | 표본 | 결과 (rebase 전 → 이번) |
|---|---|---|
| rmf_bid 완주 driver → lift_1 | 1 | PASS → PASS (162.5 s → 163.9 s, robot2) |
| 바쁜 로봇 제외 (배정 뒤 · 0.5 s 간격) | 각 1 | PASS → PASS (robot2 · robot1) |
| 첫 이동 중 취소 → 복귀 · 대기 | 10 | PASS → PASS (10/10 · 10/10) |
| `not_owned_by_control` 거부 (dispatch 15건) | 15 | 0 → 0 |
| own 폴백 · 입찰 실패 · 정지 미확인 | 15 | 0 → 0 |
| own 회귀 | 1 | PASS → PASS (167.5 s → 169.8 s, robot1) |

## 별도 관찰
`rmf_bid-key.log` 의 원본 `rmf_bid-rmf-control.log` 끝(모든 시나리오 종료 · SIGINT 종료 중)에 `control_node` 의 rclpy `RCLError: the given context is not valid` Traceback 1건과 exit code 1. 시험 판정 구간 밖이며 지난 실행(rebase 전 3개 로그)에는 없었다. 종료 경쟁으로 보이나 원인은 조사하지 않았다(NOT INVESTIGATED).

## NOT TESTED
4대 구성, 흡착 품목(`stock_box_*`)의 입찰, 실제 RMF 입찰 시간 초과 폴백, 관제 재시작, Isaac.

## 재현
`experiments/issue_026_rmf_l3b/kit/README.md`
