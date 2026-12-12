# run_20261212T140930544534Z_jeong-xps_issue_022_nav_handoff_d6c7d11e

## 목적과 조건

- 목적 | P0 위치와 2대 양보 기하 CPU 회귀
- 가설 | wait/park 좌표 간격 및 정적 경로 판단의 기존 단위 회귀가 모두 통과한다
- 구성 | CPU only; unit/fake; ROS nodes and Isaac Sim not run
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / 556c36b43db38d984ea819eca7ab4123cd536175
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c './test.sh && PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test/test_encounter_geometry.py'
```

- 시작 / 종료 | 2026-12-12T14:09:30.572416+00:00 / 2026-12-12T14:09:51.792188+00:00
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
