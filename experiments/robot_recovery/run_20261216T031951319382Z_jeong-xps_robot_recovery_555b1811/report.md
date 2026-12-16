# run_20261216T031951319382Z_jeong-xps_robot_recovery_555b1811

## 목적과 조건

- 목적 | 최종 CPU 회귀 전체 348건
- 가설 | Recovery 서비스 연결, 진단 출력, GUI 연동 후 기존 관제/GUI 회귀가 모두 통과한다
- 구성 | CPU; test.sh; pure unit/Fake, ROS graph not used; ROS Jazzy installed
- 관련 이슈 | N/A
- Git | feat-robot-recovery / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-16T03:19:51.393897+00:00 / 2026-12-16T03:20:43.093407+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다. pytest 결과는 348 passed,
종료 코드 0이다. 복구 전용 가드 5건은 [개별 Run](../run_20261216T031322615584Z_jeong-xps_robot_recovery_47eaed0f/report.md)에
상세 판정이 있다. 별도 domain 145 `fake_all` 2대 cycle은 [Fake smoke Run](../run_20261216T031106478159Z_jeong-xps_robot_recovery_fake_smoke_d145/report.md) 참조.

실제 Isaac/RMF adapter·로봇 물리 검증, 주행 오차, 배터리·정지 시간은 NOT TESTED/N/A.
Dirty source 검토본과 baseline diff는 [config](config/) 및 [config.diff](config.diff)에 보존했다.

![실측 그래프](figures/measurements.png)
