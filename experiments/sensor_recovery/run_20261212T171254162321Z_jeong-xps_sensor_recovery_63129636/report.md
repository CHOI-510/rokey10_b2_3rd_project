# run_20261212T171254162321Z_jeong-xps_sensor_recovery_63129636

## 목적과 조건

- 목적 | 4개 namespace 방향별 행렬 및 encoder 장애 복구
- 가설 | 유효 twist 발행은 독립적이며 장애 구간을 적분하지 않는다
- 구성 | ROS Jazzy SYNTHETIC; 4 private clocks; DDS domain 157 localhost
- 관련 이슈 | N/A
- Git | agent/sensor-input / 6b735be07411d5cf9190e8ee4345d52d20dc69a5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_wheel_recovery.py'
```

- 시작 / 종료 | 2026-12-12T17:12:54.213486+00:00 / 2026-12-12T17:13:10.736689+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)
