# run_20261212T181130497614Z_jeong-xps_nav_integration_1d327f68

## 목적과 조건

- 목적 | regression: control_db_restart (corrected invocation)
- 가설 | N/A
- 구성 | Jazzy CPU, domain 196, merged agent/nav-integration + EKF reset gate
- 관련 이슈 | #30
- Git | agent/nav-integration / 7d4ece8e7c10431df219d052cb733457a1d737ac
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
python3 tools/experiment/check_control_db_restart.py /home/eunjeong/3rd_project_ws/src/repair_project/experiments/nav_integration/run_20261212T180623441641Z_jeong-xps_nav_integration_920e9949/logs/repair_fake.db
```

- 시작 / 종료 | 2026-12-12T18:11:30.538543+00:00 / 2026-12-12T18:11:31.943213+00:00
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
