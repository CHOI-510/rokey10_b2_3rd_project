# run_20261212T140543940627Z_jeong-xps_issue_022_nav_handoff_2bdc1355

## 목적과 조건

- 목적 | P0 좌표 간격 및 기존 관제 회귀 확인
- 가설 | 기존 wait/park 간격이 기준을 만족하고 설정 검사가 회귀를 막으며, 관제 fake 및 DB 테스트가 유지된다
- 구성 | CPU fake/unit only; no ROS physics; current local branch
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / 556c36b43db38d984ea819eca7ab4123cd536175
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -lc ./test.sh
```

- 시작 / 종료 | 2026-12-12T14:05:43.967777+00:00 / 2026-12-12T14:06:04.203326+00:00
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
