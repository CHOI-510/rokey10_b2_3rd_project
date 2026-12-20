# run_20261217T104719572944Z_IsaacSim01_system_integration_e8df9745

## 목적과 조건

- 목적 | 수동 재시작용 오프라인 DB 초기화 검사
- 가설 | N/A
- 구성 | 임시 SQLite DB, 실행 프로세스 모의, Isaac 및 ROS 통합 미실행
- 관련 이슈 | N/A
- Git | feat-simulation-reset / 9f07a8d2480138d60d538835c69317815cf63f83
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=operations/repair_database python3 -m pytest -q operations/repair_database/test/test_db.py operations/repair_database/test/test_reset_command.py
```

- 시작 / 종료 | 2026-12-17T10:47:19.604915+00:00 / 2026-12-17T10:47:20.193088+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

20 passed, 1 failed: 실행 환경의 PYTHONPATH에서 repair_common을 누락했다. 이후 정상 경로로 재실행했다. 물리·ROS 통합은 NOT TESTED. 그래프 생성은 NumPy/matplotlib 불일치로 실패했다. 원본 로그는 실행 호스트의 /tmp/repair-simulation-reset/experiments/system_integration/run_20261217T104719572944Z_IsaacSim01_system_integration_e8df9745/logs 에만 있다.
