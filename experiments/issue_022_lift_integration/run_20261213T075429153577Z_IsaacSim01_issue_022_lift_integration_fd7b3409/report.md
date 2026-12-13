# run_20261213T075429153577Z_IsaacSim01_issue_022_lift_integration_fd7b3409

## 목적과 조건

- 목적 | 리프트 및 Isaac 통합 변경 PR 회귀 테스트
- 가설 | 기존 ROS 패키지 및 GUI/장비 회귀 테스트가 통과한다
- 구성 | 현재 fix-22-lift-car-contact dirty tree, ./test.sh
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-13T07:54:29.181660+00:00 / 2026-12-13T07:54:45.661853+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

`./test.sh`는 pytest 106개 통과(exit 0). ROS_DOMAIN_ID=137에서 추가 실행한
`./test.sh --smoke`도 fake 통합 한 사이클을 완료하고 통과(exit 0).
smoke 결과는 Run
[`run_20261213T075536266401Z_IsaacSim01_issue_022_lift_integration_134b6931`](../run_20261213T075536266401Z_IsaacSim01_issue_022_lift_integration_134b6931/report.md)에
별도 기록했다. 이 회귀 테스트는 Fake 환경이며 실제 Isaac 물리 결과로 해석하지 않는다.

![실측 그래프](figures/measurements.png)
