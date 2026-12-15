# repair_database · SQLite 저장과 통계

> 기준: PR #75 브랜치 `fix-new-items-integration` (`425a7c1`). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC B. ament_python 패키지로 관제와 같은 프로세스에서 쓴다. 의존 라이브러리는 Python 표준 `sqlite3`뿐이다. 관제는 `open_db(path)`로 열고, 리포트는 `RepairDB(path)`로 연다.

```bash
ros2 run repair_database db_report
ros2 run repair_database db_report --db /tmp/repair_fake.db -n 10 --csv /tmp/repair-report
ros2 run repair_database db_report --robot robot2        # robot2 가 참여한 작업
ros2 run repair_control db_report --db /tmp/repair_fake.db
```

운영 기본값은 `~/.ros/repair.db`, fake 기본값은 `/tmp/repair_fake.db`다. 예전 DB 파일은 열 때 스키마 v9로 자동 갱신되고(옛 `tool_set_a/b` 재고는 `toolbox_A/B`로 이관), Python import `repair_control.db`도 호환한다.

| 테이블 | 내용 |
|---|---|
| `inventory` | 재고 (재시작해도 유지) |
| `tasks` · `task_items` · `task_robots` | 작업 이력 · 작업별 품목 · 참여 로봇 |
| `task_steps` | 단계별 소요 · 성공 |
| `waits` | 장소 대기 (로봇 점유 · 장비 구역 잠금) — 병목 측정 |
| `events` | 알림 로그 |
| `equipment_log` | 장비 명령 이력 |
| `rmf_requests` · `rmf_execution_grants` | `move_backend:=rmf` 일 때 RMF 요청 원장과 허용 목적지 |

- 작업 등록 + 재고 차감은 한 트랜잭션. 실패하면 요청이 거절되고 아무것도 바뀌지 않는다.
- 단계 · 대기 · 알림 · 장비 같은 기록 쓰기는 실패해도 예외를 던지지 않는다 (로봇 작업 결과에 영향 없음, `on_error`로 알림).
- 손상된 파일은 옆으로 옮기고 새로 시작, 열 수 없으면 메모리 DB로 시작 (관제는 계속 동작).

`./test.sh`로 DB 단위 테스트와 관제 통합 테스트를 실행한다. 쓰기 규칙 · 복구 · 리포트 기준은 [저장 구조](../docs/DATABASE.md).
