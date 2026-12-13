# run_20261212T165451894887Z_jeong-xps_sensor_input_09ec8bb7

## 목적과 조건

- 목적 | ROS Jazzy 센서 EKF 및 clock rewind 재현
- 가설 | 초기 clock 공급 후 센서 구독을 시작하고 합성 속도에 수렴
- 구성 | CPU SYNTHETIC, domain 157 LOCALHOST, 30 Hz sim clock and wall pacing
- 관련 이슈 | N/A
- Git | agent/sensor-input / abf458428734acc007b54def85f66ef395b2ed31
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_sensor_ekf.py'
```

- 시작 / 종료 | 2026-12-12T16:54:51.954316+00:00 / 2026-12-12T16:55:02.856754+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)
