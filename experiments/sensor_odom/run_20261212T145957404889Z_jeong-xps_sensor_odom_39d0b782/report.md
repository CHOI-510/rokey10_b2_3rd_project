# run_20261212T145957404889Z_jeong-xps_sensor_odom_39d0b782

## 목적과 조건

- 목적 | P1 install validation after excluding experiment artifacts from colcon discovery
- 가설 | colcon ignore marker prevents config snapshots from being treated as duplicate ROS packages and requested packages install
- 구성 | ROS Jazzy; CPU symlink build; experiments excluded from ROS package discovery; no physics
- 관련 이슈 | #30
- Git | feat-sensor-odom / fc3e8b1b91f07b44135f00fd88e7c2a65b7a8ab1
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/eunjeong/3rd_project_ws && colcon build --symlink-install --packages-up-to repair_bringup'
```

- 시작 / 종료 | 2026-12-12T14:59:57.434075+00:00 / 2026-12-12T15:00:08.704033+00:00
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
