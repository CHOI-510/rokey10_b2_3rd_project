# PR #30 독립 검증

기준 9c59049, jeong-xps, ROS 2 Jazzy, localhost Domain 159. Isaac/실물 시험 미실행. 기록기는 호스트 자원을 1초 wall 간격으로 수집한다. 실제 센서율, 위치 오차, GPU 부하 및 시뮬레이션 계측은 N/A다.

| Run ID 끝 | 결과 및 바뀐 조건 |
|---|---|
| d26042c0 | CPU 독립 colcon 11개 패키지 성공. setuptools 경고 기록. |
| e993269f | 공통 106 통과 후 테스트 import 실패. ROS 전체 setup과 PhysX 모듈 PYTHONPATH 필요. |
| ee9933bb | 빌드 종료 전 Fake 실행을 시도해 overlay 미확보로 실패. |
| 7694f9a1 | 전체 ROS 및 독립 overlay source, PhysX 모듈 검색 경로 추가. 106+39 CPU 테스트 통과, footprint 9곳 각 1,927 표본 free/inside. 0.025 m grid, 1.2×1.0 m 모델. |
| 3071919b | 독립 overlay로 재실행. 4대 등록 및 namespace 계약 통과, 실제 Fake 배정은 2대. T001 SUCCESS, 로봇별 성공 단계 11개, tray 대기 두 건 acquired, SQLite quick_check ok. 기록기 전체 wall 168.489 s. |
| 13750af3 | 합성 정상 입력 시험에서 WheelOdometry 생성 실패. STRING_ARRAY override를 BYTE_ARRAY로 기대. |
| 9e06f330 | 합성 clock-reset 시험에서도 동일한 초기화 실패. 점프 자체는 실행되지 않음. |

완전한 Run ID는 각 디렉터리의 metadata.json에 있다. 로컬 전용 원본은 `ws_validation/validation_artifacts/nav_validation`에 약 2.9 MiB이며, 해당 호스트의 동일 사용자에게 읽기 권한이 필요하다. per-run logs, 리뷰한 설정 스냅샷, resources.csv, PNG/SVG, 격리된 Fake SQLite가 그 경로에 있다. 저장소에는 메타데이터, 명령 및 검토한 DB 요약을 공유한다.

재현은 각 `commands.sh` 및 [독립 인수인계](../../docs/archive/HANDOFF_VALIDATION.md)를 참조한다. Fake의 0개 dynamic TF는 예상 조건이다. GUI/Web, 물리 위치 및 센서 지표는 NOT TESTED다. 실패·취소·OFFLINE·재접속 주입은 이번 4대 E2E 범위에서 실행되지 않았다.
