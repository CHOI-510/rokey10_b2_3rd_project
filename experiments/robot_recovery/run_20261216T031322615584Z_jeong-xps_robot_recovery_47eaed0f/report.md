# run_20261216T031322615584Z_jeong-xps_robot_recovery_47eaed0f

## 목적과 조건

- 목적 | FAILED 로봇 복구 가드 CPU/Fake 회귀
- 가설 | 작업자 확인·FAILED·idle·online·비 ESTOP·비격리 조건만 기존 summon 이동을 시작한다
- 구성 | CPU Fake; ROS_DOMAIN_ID=145 별도 fake_all smoke; Ubuntu/ROS Jazzy
- 관련 이슈 | N/A
- Git | feat-robot-recovery / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
python3 -m pytest -q repair_control/test/test_robot_recovery.py
```

- 시작 / 종료 | 2026-12-16T03:13:22.682651+00:00 / 2026-12-16T03:13:25.508739+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 판정 근거

- 복구 단위 CPU/Fake | PASS · 5/5 (작업자 확인 누락, 비FAILED/작업 중/격리/보유/오프라인, 비상정지·잘못된 장소 거절, 기존 소환 위임, 소환 거절 상태 유지)
- ROS 도메인 | 이 단위 시험은 ROS 그래프를 사용하지 않음. 별도 Fake 통합 smoke는 [Recovery Fake smoke run](../run_20261216T031106478159Z_jeong-xps_robot_recovery_fake_smoke_d145/report.md) 참조.
- 후속 최종 CPU 전체 회귀 | [348건 PASS](../run_20261216T031951319382Z_jeong-xps_robot_recovery_555b1811/report.md), 2026-12-16T03:19:51Z–03:20:43Z
- 물리 검증 | NOT TESTED · CPU/Fake only. Isaac·실로봇의 물리 상태 확인과 adapter 기반 이동은 이 실행의 범위 밖.
- 실행 시 source snapshot 및 diff | [config](config/) · [config.diff](config.diff)

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 코드 0 및 5개 assertion 통과를 합격 기준으로 했다. 위치 오차, 정지 시간,
배터리, Isaac 물리값은 이 CPU 단위 실행에서 측정하지 않았다. 회귀 비교는 기존
전체 CPU Fake 테스트 348건 및 fake_all smoke 결과를 함께 기록한다.

![실측 그래프](figures/measurements.png)
