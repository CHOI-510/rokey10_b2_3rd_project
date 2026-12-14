# 초기 E2E, 장비 실패 후 로거 예외

- 결과는 **FAIL**, 종료 코드 1.
- 조건은 CPU Fake; Docker network none; DDS 183 LOCALHOST. recorder의 ROS 값은 호스트 값이며 컨테이너 값은 Jazzy, 도메인 183이다.
- 로컬 원본은 호스트 `jeong`의 `/tmp/d10-live.zChpYsld` (43393594 bytes)에서 확인한다. stdout/stderr, 설정, 실행 시각 및 명령은 `d10_live/run_20261212T161417007491Z_jeong_d10_live_f26028e3`에 있다. 공유 저장소에는 메타데이터와 관측값만 올린다.
- 초기 E2E는 정상 케이스 한 건을 기록했다. 장비 실패에서 rclpy 로거 심각도 충돌로 완료 콜백이 누락됐다. 새 파일의 당시 전체 스냅샷은 NOT RECOVERABLE.
- 목적, 비교, 한계 및 재현 명령은 [종합 보고서](../../../REPORT.md)를 참조한다.
