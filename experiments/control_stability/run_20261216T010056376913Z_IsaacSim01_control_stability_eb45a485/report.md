# run_20261216T010056376913Z_IsaacSim01_control_stability_eb45a485

## 목적과 조건

- 목적 | 기준 ad9b8a8 단위 회귀
- 가설 | PYTHONNOUSERSITE=1로 사용자 site NumPy ABI 간섭이 제거된다
- 구성 | CPU only; ROS_DOMAIN_ID=139; ROS_LOCALHOST_ONLY=1; Isaac NOT RUN; 임시 DB는 Smoke에서 사용
- 관련 이슈 | #95 #96
- Git |  / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/rokey/verify_control_ws/install/setup.bash && export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=139 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp && ./test.sh'
```

- 시작 / 종료 | 2026-12-16T01:00:56.410305+00:00 / 2026-12-16T01:01:35.853688+00:00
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
