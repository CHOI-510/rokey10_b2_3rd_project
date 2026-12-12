# run_20261212T150824855217Z_jeong-xps_sensor_odom_679d26f3

## 목적과 조건

- 목적 | P1 wheel odometry and comparison artifact CPU regression
- 가설 | final pseudoinverse and timestamp tests plus four-source interpolation/alignment and CSV/JSON/plot output pass synthetic CPU tests
- 구성 | CPU synthetic streams only; no actual robot calibration/topics, Isaac, or GPU
- 관련 이슈 | #30
- Git | feat-sensor-odom / fc3e8b1b91f07b44135f00fd88e7c2a65b7a8ab1
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && ./test.sh && PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test/test_wheel_kinematics.py repair_navigation/test/test_odom_compare.py && python3 -m py_compile repair_navigation/repair_navigation/wheel_kinematics.py repair_navigation/repair_navigation/wheel_odometry.py repair_navigation/repair_navigation/tools/odom_compare.py repair_navigation/tools/odom_compare.py repair_bringup/launch/robot.launch.py repair_bringup/launch/pc_a.launch.py'
```

- 시작 / 종료 | 2026-12-12T15:08:24.880984+00:00 / 2026-12-12T15:08:47.605083+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 17] File exists: '/home/eunjeong/3rd_project_ws/src/repair_project/experiments/sensor_odom/run_20261212T150824855217Z_jeong-xps_sensor_odom_679d26f3/config/odom_compare.py'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## Artifact recovery

The recorder reported a basename collision because both the installed comparator module and source-tree wrapper are named `odom_compare.py`. The source wrapper snapshot was copied as `config/odom_compare_source_entry.py`; the test result remains PASS and the original collision is retained in `summary.json` for audit.
