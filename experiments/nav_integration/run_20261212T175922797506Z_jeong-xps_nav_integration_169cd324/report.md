# run_20261212T175922797506Z_jeong-xps_nav_integration_169cd324

## 목적과 조건

- 목적 | Fake topology four_spawn_two_drive (CPU, no Isaac), server probe
- 가설 | all four register; only selected robots answer MoveTo; selected goals succeed
- 구성 | fake_nav, Jazzy CPU, domain 190, scenario=four_spawn_two_drive; supersedes earlier graph-probe runs (probe counted clients)
- 관련 이슈 | #30
- Git | agent/nav-integration / 7d4ece8e7c10431df219d052cb733457a1d737ac
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash tools/experiment/run_nav_integration_fake.sh four_spawn_two_drive
```

- 시작 / 종료 | 2026-12-12T17:59:22.831629+00:00 / 2026-12-12T18:00:19.431789+00:00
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
