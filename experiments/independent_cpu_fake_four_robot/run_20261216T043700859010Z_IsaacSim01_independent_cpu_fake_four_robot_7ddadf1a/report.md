# run_20261216T043700859010Z_IsaacSim01_independent_cpu_fake_four_robot_7ddadf1a

## 목적과 조건

- 목적 | 4 robot independent control-state and reservation isolation
- 가설 | four FakeRobot objects retain independent states, tasks, locations and reservations
- 구성 | CPU; ROS_DOMAIN_ID=139; LOCALHOST; PYTHONNOUSERSITE=1; existing workspace overlay; no ROS launch, GUI or simulator
- 관련 이슈 | RMF_L1_L2_control_reliability
- Git |  / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/rokey/verify_control_ws/install/setup.bash && export ROS_DOMAIN_ID=139 ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONPATH="$PWD/repair_common:$PWD/repair_control:$PWD/repair_control/test:$PWD/repair_database:$PWD/repair_gui:${PYTHONPATH:-}" && python3 -m pytest -vv experiments/independent_cpu_fake/run_20261216T042305810727Z_IsaacSim01_independent_cpu_fake_737ce86f/unit/test_four_robot_independence.py'
```

- 시작 / 종료 | 2026-12-16T04:37:00.888928+00:00 / 2026-12-16T04:37:01.472584+00:00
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
