# run_20261212T151056304670Z_jeong-xps_sensor_odom_5e6dba51

## 목적과 조건

- 목적 | P1 install comparator console entrypoint and wheel odometry node
- 가설 | updated navigation package installs both sensor nodes and the offline/ROS comparator entrypoint
- 구성 | ROS Jazzy CPU colcon; experiments ignored for package discovery; no runtime ROS graph or physics
- 관련 이슈 | #30
- Git | feat-sensor-odom / fc3e8b1b91f07b44135f00fd88e7c2a65b7a8ab1
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/eunjeong/3rd_project_ws && colcon build --symlink-install --packages-up-to repair_bringup && source install/setup.bash && ros2 pkg executables repair_navigation | grep -E "wheel_odometry|odom_compare"'
```

- 시작 / 종료 | 2026-12-12T15:10:56.334498+00:00 / 2026-12-12T15:11:09.069767+00:00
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
