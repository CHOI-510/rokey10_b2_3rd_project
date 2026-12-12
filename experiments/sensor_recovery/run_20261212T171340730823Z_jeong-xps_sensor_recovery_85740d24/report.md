# run_20261212T171340730823Z_jeong-xps_sensor_recovery_85740d24

## 목적과 조건

- 목적 | 확장 USD 정적 조사와 CPU 센서 및 비교 회귀
- 가설 | 저장 USD에서 visual과 collider 반경을 추출하고 기존 및 오류 검사 통과
- 구성 | CPU OpenUSD 26.11, ROS Jazzy Python; no Isaac physics
- 관련 이슈 | N/A
- Git | agent/sensor-input / 6b735be07411d5cf9190e8ee4345d52d20dc69a5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:/tmp/repair-sensor-usd:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/inspect_navigation_usd.py isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd > "$EXPERIMENT_RUN_DIR/usd_geometry.json" && python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test && python3 -c "from rclpy.exceptions import RCLError" && python3 -m py_compile isaacpjt/repair_shop/tools/{check_sensor_ekf,check_wheel_recovery,inspect_navigation_usd}.py repair_navigation/repair_navigation/{wheel_odometry,tools/odom_compare}.py && git diff --check'
```

- 시작 / 종료 | 2026-12-12T17:13:40.771924+00:00 / 2026-12-12T17:13:46.763324+00:00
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
