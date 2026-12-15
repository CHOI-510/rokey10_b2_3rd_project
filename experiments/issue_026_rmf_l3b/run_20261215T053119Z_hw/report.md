# #26 L3-B 혼합 하드웨어 — 그리퍼 품목은 그리퍼 로봇만 입찰

호스트 jeong · `feat-26-rmf-l3b` `3a3c693` (clean) · Docker `repair-rmf:jazzy` `--network none` · adapter `82793bb` · ROS_DOMAIN_ID 41 · Fake robot1 · robot2 · wall 시간 · exit 0.
robot2 를 빌드 사본에서만 `hardware: suction` 으로 바꿨다(저장소 설정은 그대로). 앞선 실행에서 RMF 는 두 로봇이 다 참가하면 robot2 를 골랐다.

| 항목 | 표본 | 결과 |
|---|---|---|
| driver 입찰 → robot1 배정 (robot2 참가 제외) | 4 | PASS · 4/4 robot1 |
| robot1 작업 중 · 유휴는 흡착뿐 → wrench 요청 | 3 | PASS · 접수 거절 `배정 가능한 로봇 없음` |
| 0.5 s 간격 2건 (두 번째는 접수 뒤 앞 입찰 대기) | 1 | PASS · 입찰 없이 CANCELED `배정 가능한 로봇 없음: wrench` |
| 원장 dispatch 행 | — | 4건 모두 robot1 (거절된 요청은 입찰 안 함) |

입찰이 없는 동안의 참가 목록은 유휴 로봇 전부(흡착 포함)이고, 입찰 직전에 품목 조건으로 좁혀 0.5 s 뒤 보낸다.

## NOT TESTED
4대 구성, 흡착 품목(`stock_box_*`, main #69)의 입찰, main 최신 병합본의 Fake, 실제 RMF 입찰 시간 초과 폴백, 관제 재시작, Isaac.

## 재현
`experiments/issue_026_rmf_l3b/kit/README.md`
