# run_20261217T104452295154Z_IsaacSim01_system_integration_2df93927

## 목적과 조건

- 목적 | 시뮬레이션 DB 초기화 기초 검사
- 가설 | N/A
- 구성 | 임시 SQLite DB, ROS와 Isaac 물리 미실행
- 관련 이슈 | N/A
- Git | feat-simulation-reset / 4b41b967e5ebd308a664becc5f344fdb48059f30
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=operations/repair_database python3 -m pytest -q operations/repair_database/test/test_db.py -k simulation_reset
```

- 시작 / 종료 | 2026-12-17T10:44:52.621450+00:00 / 2026-12-17T10:44:52.869792+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

임시 SQLite DB에서 기본 재고 복원 및 작업·이벤트·장비 기록 삭제와 잘못된 설정 거절을 검사했다: 2 passed. Stop/Play 연결, 관제 스레드 종료, 로봇·에셋 및 RMF 통합은 NOT TESTED이며 아직 구현되지 않았다. 그래프 생성은 로컬 NumPy/matplotlib 불일치로 실패했다. 원본 로그는 실행 호스트 로컬 /tmp/repair-simulation-reset/experiments/system_integration/run_20261217T104452295154Z_IsaacSim01_system_integration_2df93927/logs 에 있다.
