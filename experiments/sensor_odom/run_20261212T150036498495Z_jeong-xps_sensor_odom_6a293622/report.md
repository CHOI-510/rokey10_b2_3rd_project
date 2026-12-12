# run_20261212T150036498495Z_jeong-xps_sensor_odom_6a293622

## 목적과 조건

- 목적 | sensor_odom refuses uncalibrated wheel configuration
- 가설 | default empty robot coefficients cause launch to stop with an explicit calibration message before starting nav nodes
- 구성 | built ROS overlay; domain 156 localhost-only; CPU launch validation; no Isaac/physics
- 관련 이슈 | #30
- Git | feat-sensor-odom / fc3e8b1b91f07b44135f00fd88e7c2a65b7a8ab1
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/eunjeong/3rd_project_ws/install/setup.bash && export ROS_DOMAIN_ID=156 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp && if ros2 launch repair_bringup robot.launch.py ns:=robot1 sensor_odom:=true >/tmp/p1_missing_wheel_config.log 2>&1; then cat /tmp/p1_missing_wheel_config.log; echo "launch unexpectedly accepted empty coefficients"; exit 1; fi; cat /tmp/p1_missing_wheel_config.log; grep -Fq "sensor_odom requires four verified wheel_names and a row-major 12-value wheel_rate_matrix" /tmp/p1_missing_wheel_config.log'
```

- 시작 / 종료 | 2026-12-12T15:00:36.524975+00:00 / 2026-12-12T15:00:37.720870+00:00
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
