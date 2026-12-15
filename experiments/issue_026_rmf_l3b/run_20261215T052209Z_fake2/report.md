# #26 L3-B Fake 2대 회귀 — 입찰 참가 `requires` 제한 뒤

호스트 jeong · `feat-26-rmf-l3b` `3a3c693` (clean) · Docker `repair-rmf:jazzy` `--network none` · adapter `82793bb` · ROS_DOMAIN_ID 41 · Fake robot1 · robot2 · wall 시간 · exit 0.
`run_20261215T050212Z_fake2` 와 같은 kit · 조건이고, 바뀐 것은 코드(`7c3fffd` → `3a3c693`)다. 두 로봇 모두 gripper.

| 항목 | 표본 | 결과 (이전 → 이번) |
|---|---|---|
| rmf_bid 완주 driver → lift_1 | 1 | PASS → PASS (161.8 s → 162.5 s, robot2) |
| 바쁜 로봇 제외 (배정 뒤 · 0.5 s 간격) | 각 1 | PASS → PASS |
| 첫 이동 중 취소 → 복귀 | 14 | PASS → PASS |
| `not_owned_by_control` 거부 (dispatch 15건) | 15 | 0 → 0 |
| own 폴백 · 입찰 실패 · 정지 미확인 | 15 | 0 → 0 |
| own 회귀 | 1 | PASS → PASS (167.6 s → 167.5 s, robot1) |

## NOT TESTED
4대 구성, 흡착 품목(`stock_box_*`, main #69)의 입찰, main 최신 병합본의 Fake, 실제 RMF 입찰 시간 초과 폴백, 관제 재시작, Isaac.

## 재현
`experiments/issue_026_rmf_l3b/kit/README.md`
