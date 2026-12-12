# run_20261212T164845875556Z_jeong-xps_sensor_input_8d7f63e1

## 목적과 조건

- 목적 | 물리 센서 어댑터 메시지 및 기존 주행 회귀
- 가설 | N/A
- 구성 | CPU SYNTHETIC, ROS Jazzy, domain 157 LOCALHOST, no Isaac physics
- 관련 이슈 | N/A
- Git | agent/sensor-input / 3952d8c83d655c5865bb750e22d001b598ebbdf9
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test && python3 -m py_compile isaacpjt/repair_shop/sensor_input.py repair_navigation/repair_navigation/wheel_odometry.py && git diff --check'
```

- 시작 / 종료 | 2026-12-12T16:48:45.913442+00:00 / 2026-12-12T16:48:51.256095+00:00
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
