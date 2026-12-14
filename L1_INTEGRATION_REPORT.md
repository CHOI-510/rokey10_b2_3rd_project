# RMF L1 제품 통합 보고서

## 기준과 공통 계약

- 원격에서 확인한 main은 `f5ebecaf6837577ba3c95032d1f00b52620db7fe`, L1 보존 tip은 `cabcb2acfd24d54100a2d904e4855fc4f41e3056`이다. 두 이력을 독립 worktree의 통합 커밋 `51988da`로 연결했다. PR #30/#31과 뒤이은 팔·리프트 변경은 보존했다. 유일한 충돌인 정차 코드는 최신 main의 연속 pose/odom drift·DriveGate 확인을 유지하고 L1의 연속 정차 진단을 결합했다.
- 공식 L1 백업의 재현 문서에서 robot1 및 adapter `3a42bcb`를 확인했다. 기존 GPU PASS는 해당 백업의 과거 결과다. 1.31 GB 아카이브는 이번 빌드에 사용하지 않았다. [기존 L1 재현 문서](https://drive.google.com/file/d/1Wy7ag4dWJc7QToIHxxCC6antJWoVjceJ/view)
- [Common 계약](docs/l1/COMMON_CONTRACT.md), [그래프 매니페스트](docs/l1/graph-manifest.json), [정비소 그래프](docs/l1/shop-l1-graph.png)에 입력, 좌표 분류, lane 검사 및 SHA-256을 기록했다. 목적지 이름과 좌표는 기존 `locations.yaml` 그대로다. 제품 실행의 allowlist는 RMF 이름 매핑을 허용하지 않는다. 기존 FSM/UI/Web/DB/장비 인터페이스는 보존했다.

## 지도, lane, 보류 기준

`shop.yaml/PGM`의 해상도·원점·이미지 Y 변환을 기존 location editor와 맞췄다. occupied와 unknown은 막힌 셀로 취급한다. Nav2 global costmap footprint 외접 반경과 0.02 m 패딩을 합쳐 0.6885 m를 사용하고, 래스터 양자화 및 선분 샘플 간격 여유를 별도로 뺀다. 두 벽 사이와 기둥 주변은 명시적 경유점을 둔다. 장비의 좁은 끝점은 지정 yaw 직사각형 sweep을 검사하되, 실제 컨트롤러의 회전·도킹을 입증하기 전에는 CPU 후보로 둔다.

전체 18개 목적지와 경유·holding 후보를 반영했다. CPU graph는 36개 양방향 연결, live graph는 22개 양방향 연결이다. 임시 wait/park 9개와 고정 heading 접근이 필요한 실제 작업 목표는 현장 실행 허용 대상에서 제외했다. stock/tool/waste/lift는 올바른 이름과 좌표로 표현되지만 일반 회전 여유가 부족하다. live 외부 목적지는 현재 charge_A/B/C/D만 허용한다. 로봇 수와 정책은 L1 single이며, L2 경로·예약 및 holding의 현장 검증을 별도 진행해야 한다.

## 실행 및 한계

통합 실행은 패키지 잠금, 전용 DDS, relay 포트, 중복 Control/Adapter/MoveTo 등 그래프 역할, clock/TF/odom 또는 Fake AMCL, commission, Nav2/MoveTo Action을 검사한다. Control 시작 전과 후의 검사 구분은 [L1 재현](L1_REPRODUCE.md)에 있다. 현장 profile의 실제 TF/clock, 동적 장애물, 정밀 도킹, 장비 병행 이동 및 실제 L2는 NOT TESTED다. GPU/Isaac은 실행하지 않았다. 정적 래스터와 CPU pose 관찰은 물리 안전성의 승인 근거가 아니다.

## CPU 통합 재검증

- `run_20261214T014714750204Z_jeong_l1-terminal-graph_5821240f`에서 그래프 회귀 3건이 통과했고 기존 매니페스트와 새 파일은 일치했다. Isaac 반환 정차 재생 1건은 원본 `timeline.jsonl` 부재로 SKIP이다.
- L2 통합 Worktree에서 공식 L1 Adapter를 유지하고 Common yaw 전달을 복원한 실행 `run_20261214T022118230883Z_jeong_l1-yaw-restored_d864ead9`은 18개 목적지 도착, 중복 런처 차단, E-stop 후 복귀 및 기본 reservations 관제·오프스크린 Qt 회귀를 통과했다. E-stop 뒤 1.5 s 벽시계 관찰 중 Fake pose 드리프트는 0.0 m였다.
- 재현 명령과 원본 stdout/stderr는 해당 ID의 `/tmp/rokey-b2-runs` 아래 `commands.sh`와 `logs/stdout-stderr.log`에 있다. 실제 물리 정차, 이동 궤적 물리 분리, 장비 연동 및 Isaac은 NOT TESTED다.
