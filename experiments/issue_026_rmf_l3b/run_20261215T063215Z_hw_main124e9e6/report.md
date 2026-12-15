# #26 L3-B 혼합 하드웨어 — 최신 main(#69 · #70 포함) 병합본

호스트 jeong · `feat-26-rmf-l3b` `25ad3cc` (clean · origin/main `124e9e6` 위 rebase 병합본) · Docker `repair-rmf:jazzy` `--network none` · adapter `82793bb` · ROS_DOMAIN_ID 41 · wall 시간 · exit 0.
robot2 를 빌드 사본에서만 `hardware: suction` 으로 바꿨다. 앞선 `run_20261215T053119Z_hw` 와 같은 시나리오.

| 항목 | 표본 | 결과 |
|---|---|---|
| driver 입찰 → robot1 배정 | 4 | PASS · 4/4 robot1 |
| robot1 작업 중 · 유휴는 흡착뿐 → wrench 접수 | 3 | PASS · 거절 `배정 가능한 로봇 없음` |
| 0.5 s 간격 2건 | 1 | PASS · 입찰 없이 CANCELED `배정 가능한 로봇 없음: wrench` |

## NOT TESTED
4대 구성, 흡착 품목(`stock_box_*`)의 입찰, 실제 RMF 입찰 시간 초과 폴백, 관제 재시작, Isaac.

## 재현
`experiments/issue_026_rmf_l3b/kit/README.md`
