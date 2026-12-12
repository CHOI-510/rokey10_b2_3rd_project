# run_20261212T170034364812Z_jeong-xps_sensor_input_36ae4354

## 목적과 조건

- 목적 | 고유 namespace 격리로 ROS Launch YAML 및 EKF 재검증
- 가설 | wheel odom 발행자가 한 개이며 두 EKF epoch에서 수렴한다
- 구성 | CPU SYNTHETIC, ROS Jazzy, robot_localization 3.8.4, domain 157 LOCALHOST, private clock
- 관련 이슈 | N/A
- Git | agent/sensor-input / 82c539be6a5cc6474b03190e0eb55ce7fa2281d7
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_sensor_ekf.py'
```

- 시작 / 종료 | 2026-12-12T17:00:34.408182+00:00 / 2026-12-12T17:00:54.222760+00:00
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

Jazzy `launch_ros.actions.Node`로 wheel YAML과 `use_sim_time` 오버라이드를
전달했다. 초기화 뒤 `GetParameters`로 STRING_ARRAY, DOUBLE_ARRAY 및 값을
검증했다. 전체 `robot.launch.py` 스택은 NOT TESTED다.
합성 JointState 입력은 총 240개, wheel odom 240개, filtered odom과 TF는
각 151개다. 초기 및 재시작 EKF 마지막 vx는 각각 0.1862, 0.2044 m/s이며
합성 기준 0.2 m/s에 대한 허용 오차 ±0.03 m/s 이내다.
Clock rewind 동안 wheel odom은 단독으로 복구했고, EKF는 재기동한 후
새 timestamp로 다시 수렴했다. CSV/JSON과 플롯의 series 이름은 저장된
timestamp를 기준으로 세 구간을 구분하도록 사후 정리했다.
