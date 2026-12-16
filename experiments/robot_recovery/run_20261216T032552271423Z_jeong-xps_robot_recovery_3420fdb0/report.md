# run_20261216T032552271423Z_jeong-xps_robot_recovery_3420fdb0

## 목적과 조건

- 목적 | RMF graph mock 포함 최종 CPU 회귀
- 가설 | 외부 RMF graph gate를 mock하면 미승인 목적지는 차단되고 승인 목적지는 기존 summon 계약을 재사용한다
- 구성 | CPU Fake; full test.sh; external fleet adapter mocked; ROS graph not used
- 관련 이슈 | N/A
- Git | feat-robot-recovery / 8cef0134dd93efa569ca59d89302bb015de77ac3
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-16T03:25:52.341794+00:00 / 2026-12-16T03:26:46.388790+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다. pytest 결과는 349 passed,
종료 코드 0이다. 복구 전용 6건에는 외부 fleet adapter graph 허용 여부 mock이 포함된다.
미승인 목적지는 거절하고 승인된 목적지는 관제의 기존 Summon 이동 경로로 넘긴다.
외부 adapter RPC/ack 자체와 Isaac·실로봇 이동은 NOT TESTED. 위치 오차·물리 정지 시간은 N/A.

변경 source snapshot과 baseline diff는 [config](config/) 및 [config.diff](config.diff)에 있다.

![실측 그래프](figures/measurements.png)
