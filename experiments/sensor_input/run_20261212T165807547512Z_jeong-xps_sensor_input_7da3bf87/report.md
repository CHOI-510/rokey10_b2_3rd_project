# run_20261212T165807547512Z_jeong-xps_sensor_input_7da3bf87

## 목적과 조건

- 목적 | ROS Launch YAML, 합성 EKF, wheel rewind 및 EKF 재시작
- 가설 | 각 EKF 기동에 clock 공급과 DDS 준비 확인 후 두 epoch에서 수렴
- 구성 | CPU SYNTHETIC, ROS Jazzy, robot_localization 3.8.4, domain 157 LOCALHOST
- 관련 이슈 | N/A
- Git | agent/sensor-input / 82c539be6a5cc6474b03190e0eb55ce7fa2281d7
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH="$PWD/repair_navigation:${PYTHONPATH:-}"; python3 isaacpjt/repair_shop/tools/check_sensor_ekf.py'
```

- 시작 / 종료 | 2026-12-12T16:58:07.599282+00:00 / 2026-12-12T16:58:24.316305+00:00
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
