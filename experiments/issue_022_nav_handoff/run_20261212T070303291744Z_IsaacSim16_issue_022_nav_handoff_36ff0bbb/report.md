# run_20261212T070303291744Z_IsaacSim16_issue_022_nav_handoff_36ff0bbb

## 목적과 조건

- 목적 | 908e881 병합 후 단위 테스트
- 가설 | N/A
- 구성 | 정적 및 단위 검증
- 관련 이슈 | #22
- Git | feat-1st-prep / e370d3cb3e978a496dd78502b386db4e0a56dc53
- 환경 | IsaacSim16 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c './test.sh && PYTHONPATH="$PWD/repair_navigation" python3 -m pytest -q repair_navigation/test/test_encounter_geometry.py'
```

- 시작 / 종료 | 2026-12-12T07:03:03.334297+00:00 / 2026-12-12T07:03:19.954740+00:00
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
