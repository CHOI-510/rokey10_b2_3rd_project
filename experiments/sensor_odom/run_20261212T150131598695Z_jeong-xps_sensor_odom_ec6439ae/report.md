# run_20261212T150131598695Z_jeong-xps_sensor_odom_ec6439ae

## 목적과 조건

- 목적 | P1 install sensor launch and reject missing robot coefficients
- 가설 | updated bringup installs and sensor_odom refuses empty wheel calibration with the expected clear diagnostic
- 구성 | ROS Jazzy; colcon symlink build; ROS_DOMAIN_ID=156 localhost-only; CPU launch validation only
- 관련 이슈 | #30
- Git | feat-sensor-odom / fc3e8b1b91f07b44135f00fd88e7c2a65b7a8ab1
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/eunjeong/3rd_project_ws && colcon build --symlink-install --packages-up-to repair_bringup && source install/setup.bash && export ROS_DOMAIN_ID=156 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp && if ros2 launch repair_bringup robot.launch.py ns:=robot1 sensor_odom:=true >/tmp/p1_missing_wheel_config_final.log 2>&1; then cat /tmp/p1_missing_wheel_config_final.log; echo "launch unexpectedly accepted empty coefficients"; exit 1; else cat /tmp/p1_missing_wheel_config_final.log; grep -Fq "sensor_odom requires four verified wheel_names and a row-major 12-value wheel_rate_matrix" /tmp/p1_missing_wheel_config_final.log; fi'
```

- 시작 / 종료 | 2026-12-12T15:01:31.627598+00:00 / 2026-12-12T15:01:43.647121+00:00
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
