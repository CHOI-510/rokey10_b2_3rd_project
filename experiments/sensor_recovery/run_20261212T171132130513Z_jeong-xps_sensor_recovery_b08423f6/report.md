# run_20261212T171132130513Z_jeong-xps_sensor_recovery_b08423f6

## 목적과 조건

- 목적 | Jazzy EKF rewind 자동 복구와 실제 reset 서비스
- 가설 | 프로세스 재시작 없이 지원되는 서비스가 새 epoch에서 EKF를 복구한다
- 구성 | CPU SYNTHETIC, ROS Jazzy 3.8.4, private clock, domain 157 localhost
- 관련 이슈 | N/A
- Git | agent/sensor-input / 6b735be07411d5cf9190e8ee4345d52d20dc69a5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_sensor_ekf.py --reset-service'
```

- 시작 / 종료 | 2026-12-12T17:11:32.170767+00:00 / 2026-12-12T17:11:49.787781+00:00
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
