# run_20261217T104729763823Z_IsaacSim01_system_integration_bec9d50f

## 목적과 조건

- 목적 | 수동 재시작 오프라인 DB 회귀 검사
- 가설 | N/A
- 구성 | 임시 SQLite, 정상 PYTHONPATH, 물리 및 ROS 미실행
- 관련 이슈 | N/A
- Git | feat-simulation-reset / 9f07a8d2480138d60d538835c69317815cf63f83
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=operations/repair_database:repair_common python3 -m pytest -q operations/repair_database/test/test_db.py operations/repair_database/test/test_reset_command.py
```

- 시작 / 종료 | 2026-12-17T10:47:29.802139+00:00 / 2026-12-17T10:47:30.395848+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

정상 PYTHONPATH에서 임시 SQLite DB 관련 21개 테스트가 통과했다. 백업 생성·덮어쓰기 거절·확인 옵션과 초기화를 확인했다. Isaac 및 ROS 재시작 재현성은 NOT TESTED. 그래프 생성은 NumPy/matplotlib 불일치로 실패했다. 원본 로그는 실행 호스트의 /tmp/repair-simulation-reset/experiments/system_integration/run_20261217T104729763823Z_IsaacSim01_system_integration_bec9d50f/logs 에만 있다.
