# run_20261212T171518583776Z_jeong-xps_sensor_recovery_3255194f

## 목적과 조건

- 목적 | 최종 Jazzy CPU, 4 namespace 장애 및 EKF reset 회귀
- 가설 | 장애 복구와 명시적 EKF reset이 최종 소스에서 재현된다
- 구성 | ROS Jazzy 3.8.4 SYNTHETIC, domain 157 LOCALHOST, private clocks, OpenUSD 26.11
- 관련 이슈 | N/A
- Git | agent/sensor-input / 6b735be07411d5cf9190e8ee4345d52d20dc69a5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:/tmp/repair-sensor-usd:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/inspect_navigation_usd.py isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd > "$EXPERIMENT_RUN_DIR/usd_geometry.json" && python3 -m pytest -q repair_navigation/test isaacpjt/repair_shop/test && python3 -m py_compile isaacpjt/repair_shop/sensor_input.py isaacpjt/repair_shop/tools/{check_sensor_ekf,check_wheel_recovery,inspect_navigation_usd}.py repair_navigation/repair_navigation/{wheel_odometry,tools/odom_compare}.py && git diff --check && EXPERIMENT_RUN_DIR="$EXPERIMENT_RUN_DIR" python3 isaacpjt/repair_shop/tools/check_wheel_recovery.py && mv "$EXPERIMENT_RUN_DIR/measurements.csv" "$EXPERIMENT_RUN_DIR/wheel_measured.csv" && python3 isaacpjt/repair_shop/tools/check_sensor_ekf.py --reset-service'
```

- 시작 / 종료 | 2026-12-12T17:15:18.627483+00:00 / 2026-12-12T17:15:57.646649+00:00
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

## 확인한 결과

- CPU 테스트 52개, Python compile, 변경 소스 diff 검사 통과.
- 정지, 양방향 전진축, 횡축과 회전, 복합 이동의 32개 합성 twist가 허용
  오차 1e-9 이내였다. 입력을 보낸 로봇 외 3개 namespace의 출력 카운트는
  변하지 않았다. 이상 샘플 9개에 대응하는 출력은 없었다.
- 통신 침묵과 짧은 이상 데이터 구간 모두 복구 첫 샘플의 pose는 유지됐으며
  이후 연속 정상 샘플에서 적분했다. 로봇 1 clock rewind에서 pose가 0으로
  복구됐고 로봇 2–4의 출력 카운트는 각각 8개로 유지됐다.
- 합성 단일 로봇 EKF는 자동 rewind 때 이전 12 s stamp에 머물렀다.
  `/<namespace>/reset` 호출 뒤 같은 프로세스에서 새 epoch로 복구했다.
  Wheel Odometry 200, filtered odom 158, TF 158개를 수신했다.
- Wheel 실행 일부는 Launch shutdown에서 SIGTERM으로 전환됐다. 이 전환은
  데이터 검증 종료 후 발생했다. 4대 EKF/TF 및 물리 센서 재생성은 NOT TESTED.

`wheel_measured.csv`·`wheel_measured.json`은 기대 및 실측 합성 twist,
`measurements.csv`·`measurements.json`은 wheel/EKF 시뮬레이션 시간
시계열, `usd_geometry.json`은 OpenUSD 정적 기하를 담고 있다.
GPU 실측 시계열, 스크린샷과 물리 노이즈 측정은 N/A다.
