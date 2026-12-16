# run_20261216T042305810727Z_IsaacSim01_independent_cpu_fake_737ce86f

## 목적과 조건

- 목적 | ad9b8a8 CPU Fake independent regression corrected fixtures
- 가설 | Control state machine tests pass and actual RMF scheduler handles Fake action success, cancel, failure, timeout, stale pose
- 구성 | Docker network none, CPU 2, GPU unexposed, ROS_DOMAIN_ID=139, LOCALHOST, per-case graph/HOME, source fixtures retained but Isaac Sim/Gazebo/Nav2/CUDA/YOLO/GUI NOT RUN
- 관련 이슈 | RMF_L1_L2_control_reliability
- Git |  / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'docker run --rm --network none --cpus=2 -e ROS_DOMAIN_ID=139 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e PYTHONNOUSERSITE=1 -e NVIDIA_VISIBLE_DEVICES=void -v "$PWD:/repo:ro" -v /home/rokey/repair_rmf_ws/src/repair_rmf:/adapter:ro -v /tmp/repair_independent_cpu_fake.sh:/validate.sh:ro -v "$EXPERIMENT_RUN_DIR:/work" repair-rmf:jazzy bash /validate.sh'
```

- 시작 / 종료 | 2026-12-16T04:23:05.840488+00:00 / 2026-12-16T04:25:07.326567+00:00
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
