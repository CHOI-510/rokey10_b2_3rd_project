# run_20261212T165448711375Z_jeong-xps_sensor_input_addc3560

## 목적과 조건

- 목적 | 최종 변경 기준 Python 및 YAML CPU 회귀
- 가설 | 센서 모듈과 기존 동작 회귀가 통과하고 ROS covariance 배열이 동일 타입이다
- 구성 | CPU SYNTHETIC, ROS Jazzy Python 3.12, no Isaac physics
- 관련 이슈 | N/A
- Git | agent/sensor-input / abf458428734acc007b54def85f66ef395b2ed31
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test && python3 -m py_compile isaacpjt/repair_shop/sensor_input.py isaacpjt/repair_shop/tools/{inspect_navigation_usd,check_sensor_ekf}.py repair_navigation/repair_navigation/wheel_odometry.py && git diff --check'
```

- 시작 / 종료 | 2026-12-12T16:54:48.759510+00:00 / 2026-12-12T16:54:57.031911+00:00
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
