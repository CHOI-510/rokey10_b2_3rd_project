# run_20261216T015000374718Z_IsaacSim01_control_stability_bdd33fbc

## 목적과 조건

- 목적 | 격리 Fake 전체 smoke
- 가설 | CPU Fake 관제에서 임시 SQLite DB로 smoke 작업이 SUCCESS로 끝난다
- 구성 | CPU Fake; ROS_DOMAIN_ID=139; ROS_LOCALHOST_ONLY=1; 임시 DB; Isaac NOT RUN
- 관련 이슈 | #95 #96
- Git |  / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/rokey/verify_control_ws/install/setup.bash && export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=139 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp && bash tools/experiment/run_cooperative_smoke.sh'
```

- 시작 / 종료 | 2026-12-16T01:50:00.407800+00:00 / 2026-12-16T01:51:50.720093+00:00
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
