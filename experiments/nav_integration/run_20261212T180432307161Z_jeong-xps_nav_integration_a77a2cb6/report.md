# run_20261212T180432307161Z_jeong-xps_nav_integration_a77a2cb6

## 목적과 조건

- 목적 | robot.launch mode plumbing: sensor (CPU, no Isaac), rerun
- 가설 | GT default has no wheel_odometry; sensor starts wheel_odometry+EKF reset service
- 구성 | mode=sensor, domain 192, synthetic rank-3 wheel fixture (not a robot coefficient set); supersedes rank-deficient fixture run
- 관련 이슈 | #30
- Git | agent/nav-integration / 7d4ece8e7c10431df219d052cb733457a1d737ac
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash tools/experiment/run_mode_launch_check.sh sensor /tmp/claude-1000/-home-eunjeong-3rd-project-ws-src-repair-project/566af60b-7c4e-41e6-88a2-45e28e1c78d3/scratchpad/synthetic_wheels.yaml
```

- 시작 / 종료 | 2026-12-12T18:04:32.339432+00:00 / 2026-12-12T18:05:16.745067+00:00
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
