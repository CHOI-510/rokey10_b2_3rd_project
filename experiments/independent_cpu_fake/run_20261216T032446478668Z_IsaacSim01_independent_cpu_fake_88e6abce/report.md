# run_20261216T032446478668Z_IsaacSim01_independent_cpu_fake_88e6abce

## 목적과 조건

- 목적 | ad9b8a8 CPU Fake independent regression
- 가설 | RMF scheduler and control safety state machines handle requested failures without Nav2 or GUI
- 구성 | Docker network none, CPU 2, GPU unexposed, ROS_DOMAIN_ID=139, LOCALHOST, per-case graph and HOME, Isaac/Gazebo/Nav2/CUDA/YOLO/GUI NOT RUN
- 관련 이슈 | RMF_L1_L2_control_reliability
- Git |  / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
docker run --rm --network none --cpus=2 -e ROS_DOMAIN_ID=139 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e PYTHONNOUSERSITE=1 -e NVIDIA_VISIBLE_DEVICES=void -v /home/rokey/verify_control_ws/src/repair_project:/repo:ro -v /home/rokey/repair_rmf_ws/src/repair_rmf:/adapter:ro -v /tmp/repair_independent_cpu_fake.sh:/validate.sh:ro -v :/work repair-rmf:jazzy bash /validate.sh
```

- 시작 / 종료 | 2026-12-16T03:24:46.759949+00:00 / 2026-12-16T03:24:46.779588+00:00
- 명령 종료 결과 | FAIL (125)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)
