# run_20261212T082026987786Z_IsaacSim01_issue_026_rmf_backend_e8fe75fa

## 목적과 조건

- 목적 | TF 위치 freshness 추가 후 단위 회귀
- 가설 | N/A
- 구성 | mock, ROS 미기동 · Fake E2E fsm/rmf 는 별도 재실행 PASS
- 관련 이슈 | #26
- Git | feat-26-rmf-level1 / 83f1b3e7d2d636ee87ac35e77a8e3fc244dffe16
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-12T08:20:27.022345+00:00 / 2026-12-12T08:20:45.069523+00:00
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
