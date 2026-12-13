# run_20261212T140721736838Z_jeong-xps_issue_022_nav_handoff_3035d656

## 목적과 조건

- 목적 | P0 좌표 수정 후 CPU/Fake 회귀 확인
- 가설 | wait 목적지 간격 및 park 근접성 정적 검사가 통과하고 기존 관제 및 DB 단위 테스트가 유지된다
- 구성 | CPU fake/unit only; no Isaac Sim, no physics; ROS not launched
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / 556c36b43db38d984ea819eca7ab4123cd536175
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c './test.sh && PYTHONPATH=repair_navigation python3 -m pytest -q repair_navigation/test'
```

- 시작 / 종료 | 2026-12-12T14:07:21.766240+00:00 / 2026-12-12T14:07:43.081413+00:00
- 명령 종료 결과 | FAIL (2)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)
