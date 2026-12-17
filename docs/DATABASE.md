# SQLite 저장과 리포트

> 기준: main `17dd8f8` (#105 병합) · 스키마 v10 (v9 DB 는 켤 때 하위호환 migration). 관리자 GUI 「DB · 통계」 화면이 같은 파일을 읽기 전용으로 연다. [아키텍처](ARCHITECTURE.md) · [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

기본 관제는 공통 스키마만 초기화한다. `extensions/repair_openrmf/repair_openrmf/request_ledger.py`가 RMF 실행 시 같은 DB의 `rmf_requests`와 `rmf_execution_grants`를 생성하거나 필요한 열을 추가한다. 기존 원장 행과 adapter의 DB 계약은 유지된다.

은정 · PC B. `repair_control`이 `repair_database.db`를 같은 프로세스에서 호출한다. Python 표준 `sqlite3`만 쓰고 별도 ROS 노드나 DB 서버는 없다. 고정값(장소 · 로봇 · 품목 · 장비)은 yaml, 바뀌는 값(재고 · 이력 · 알림 · 대기)만 DB에 둔다.

| 실행 | DB 파일 | 동작 |
|---|---|---|
| `control_node`, `pc_b.launch.py` | `~/.ros/repair.db` | 기존 파일 이어서 사용. 파라미터 · launch 인자 `db_path`로 변경 |
| `fake_all.launch.py` | `/tmp/repair_fake.db` | 실행할 때마다 DB 및 WAL/SHM 초기화. `reset_db:=false`로 이어서, `db_path`로 시험 파일 지정 |
| 단위 테스트 | pytest 임시 파일 또는 `:memory:` | 실제 관제 기록을 건드리지 않음 |

## 테이블 (스키마 v10)

![SQLite 구조도](img/database_schema.png)

구조도 그림은 v2 시점 것이라 아래 `rmf_requests` · `rmf_execution_grants` · `sessions` · `handoffs` 표와 v10 컬럼이 빠져 있다. 표 목록은 이 문서의 표를 기준으로 본다.

| 테이블 | 키와 필드 | 쓰는 곳 |
|---|---|---|
| `inventory` | `item` PK, `location`, `count`, `min_count`, `updated_at` | 접수(출고) · 반납/되돌림(입고) · GUI 조정 |
| `tasks` | `task_id` PK, `seq`, `workplace`, `items`, `robots`, `state`, `requested_at`, `assisting_at`, `finished_at`, `note`, v10: `task_type` · `session_id` · `fail_reason` | 접수 · 정비 시작 · 종료 · 재시작 정리 |
| `task_items` | (`task_id`, `idx`) PK, `item` | 접수 (`tasks.items`를 행으로) |
| `task_robots` | (`task_id`, `robot_id`) PK, v10: `role` (carrier · cleaner · leader · follower …) | 접수 · 종료 (회수 때 새로 배정된 로봇 포함) |
| `task_steps` | `id` PK, `task_id`, `robot_id`, `step`, `ok`, `started_at`, `ended_at` | 단계마다 (재시도는 시도마다 한 줄) |
| `waits` | `id` PK, `task_id`, `robot_id`, `location`, `holder`, `started_at`, `ended_at`, `outcome` | 장소 예약에서 막혔을 때 |
| `events` | `id` PK, `ts`, `level`, `robot_id`, `task_id`, `message`, v10: `category` (task · rmf · zone · inventory · evacuation …) | 알림 (`EventLog`) |
| `equipment_log` | `id` PK, `equipment_id`, `operation`, `target`, `result`(SUCCESS · FAILED · STOPPED), `message`, `started_at`, `ended_at` | 장비 명령 끝날 때 |
| `rmf_requests` | `request_id` PK, `payload_hash`, `request_type`, `scope`, `wire_request_id` UNIQUE, `robot_id`, `destination`, `created_at`, `submitted_at`, `updated_at`, `phase`, `booking_id`, `final_status`, `response_json`, `error`, `released_at`, `task_id` | `move_backend:=rmf` 일 때만. RMF 로 보낸 이동 · 입찰 요청 원장(중복 전송 · 재시작 뒤 상태 이어받기) |
| `sessions` | `session_id` PK, `workplace`, `opened_at`, `closed_at`, `state`, `robots`, `maintenance_done`, `note` | v10 · 작업장 세션 (최종 운영 시나리오) |
| `handoffs` | `id` PK, `session_id`, `task_id`, `kind`, `item`, `robot_id`, `ts`, `status`, `note` | v10 · 공급 · 회수 인계 원장 |
| `rmf_execution_grants` | `wire_request_id` PK, `x`, `y`, `bounds_json`, `consumed_at` | `move_backend:=rmf` 일 때만. RMF 요청 하나에 허용한 목적지 좌표와 사용 여부 |

인덱스: `tasks(seq)`, `tasks(finished_at)`, `task_steps(task_id)`, `events(task_id)`, `task_items(item)`, `task_robots(robot_id)`, `waits(location)`. 외래 키는 걸지 않는다 (관계는 아래 구조도의 점선).

- `tasks.items`, `tasks.robots` 쉼표 문자열은 GUI · 리포트 호환을 위해 남기고, 같은 내용을 `task_items`, `task_robots`에도 쓴다. 조회는 링크 테이블로 한다 (`tasks_by_robot`, `tasks_by_item`).
- `waits.holder`: 점유 로봇 id, 또는 장비 구역 잠금이면 `'<장비> 이동 중 · <구역>'`. `outcome`: `acquired`(자리 얻음) · `canceled`(기다리다 취소) · `failed`(대기 칸 이동 실패) · `aborted`(관제 재시작으로 닫힘). 막힌 순간부터 목적지를 예약할 때까지이며, 대기 칸으로 옮기는 시간은 포함하고 목적지로의 마지막 이동은 뺀다. 막히지 않은 이동은 기록하지 않는다.

## 쓰기 규칙

| 구분 | 메서드 | 실패하면 |
|---|---|---|
| **트랜잭션 쓰기** | `task_created(task, seq, stock=)`, `load_inventory`, `abort_unfinished`, 마이그레이션 | 예외 → 전부 되돌림. 관제는 요청을 「관제 내부 오류」로 거절 |
| **기록 쓰기** | `step`, `task_assisting`, `task_finished`, `wait_started/ended`, `event`, `equipment_done`, `save_inventory` | 예외 없음. `on_error`로 알리고 `write_errors` 증가. 관제는 ROS 로그 매번 + 알림 창에 처음 한 번 |

- **작업 등록 + 재고 차감은 한 트랜잭션이다.** `Inventory.take_all(items, persist=...)`가 줄어들 수량을 계산해 `db.task_created(..., stock=counts)`로 넘기고, 커밋이 성공해야 메모리 재고에 반영한다. 실패하면 DB · 메모리 재고 모두 그대로이고 작업은 목록에서 빠진다 (번호는 건너뜀).
- 같은 `task_id`를 다시 등록하면 덮어쓰지 않고 `IntegrityError`로 거절한다.
- 기록 쓰기는 로봇 작업 결과를 바꾸지 않는다. 예를 들어 단계 기록이 실패해도 그 단계는 성공으로 진행된다. (이전에는 `task_steps` 쓰기 실패가 로봇을 「내부 오류」로 FAILED 처리했다.)
- 연결 하나를 `threading.RLock`으로 감싼다. `transaction()`은 `BEGIN IMMEDIATE` · 실패 시 `ROLLBACK`이고, 안에서 또 부르면 바깥 트랜잭션에 합쳐진다.
- `PRAGMA journal_mode=WAL`, `synchronous=NORMAL`, `busy_timeout=5000`. 관제가 쓰는 중에 `db_report`를 같이 돌려도 된다.
- `close()`는 `wal_checkpoint(TRUNCATE)` 후 닫는다. 닫은 뒤 남은 작업 스레드의 기록 쓰기는 조용히 무시한다. 관제 종료 순서: executor 정지 → DB 닫기 → 노드 정리.

## 시작 · 복원 · 복구

1. `open_db(path)`로 연다.
   - 정상: `PRAGMA quick_check` = ok
   - **손상된 파일**: `<path>.corrupt-<시각>`(+ `-wal`, `-shm`)으로 옮기고 새 파일로 시작. 재고는 `inventory.yaml` 값. 알림 창에 오류로 뜬다.
   - **열 수 없음**(권한 · 폴더 없음 · 디스크): 메모리 DB로 시작. 관제 · 로봇은 동작하지만 이번 실행 기록은 남지 않는다. 알림 창에 오류로 뜬다.
2. 스키마 버전(`PRAGMA user_version`)이 9보다 낮으면 올린다(9: `move_backend:=rmf` 의 `rmf_requests` · `rmf_execution_grants` 표 추가). 12/11까지의 파일(v0)은 링크 테이블 · `waits` · 인덱스를 만들고 쉼표 문자열에서 링크 테이블을 채운다. 이미 최신이면 아무것도 안 한다.
3. `abort_unfinished()`: 끝나지 않은 작업을 `CANCELED`(「관제 재시작으로 중단」)로, 열린 대기를 `aborted`로 닫는다. 경고 알림 「트레이 · 로봇 위치 · 재고를 확인하세요」. 진행 중 작업의 FSM 재개는 하지 않는다.
4. 재고: DB 수량 유지, 위치 · 최소 수량은 yaml 값으로 갱신, yaml에 새로 생긴 품목은 추가(신규 7종은 `inventory.yaml` 초기값 0 으로 들어간다). 품목 ID 가 바뀐 공구상자는 예전 행(`tool_set_a` · `tool_set_b`)을 새 ID(`toolbox_A` · `toolbox_B`)로 옮기고, 두 행이 모두 있으면 큰 수량을 남긴다(`LEGACY_ITEMS`).
5. 작업 번호: `MAX(seq) + 1`. 최근 알림 30개 복원.

## 조회

```bash
ros2 run repair_database db_report                                      # ~/.ros/repair.db
ros2 run repair_database db_report --db /tmp/repair_fake.db -n 10 --csv /tmp/repair-report
ros2 run repair_database db_report --robot robot2                       # robot2 가 참여한 작업
ros2 run repair_control db_report --db /tmp/repair_fake.db              # 호환 경로
```

| 리포트 절 | 기준 |
|---|---|
| [요약] | 끝난 작업 수 · 성공 · 실패 · 취소. 성공률 = 성공/(성공+실패). 평균 소요 = 성공 작업의 요청→종료, 운반 = 요청→정비 시작 |
| [실패한 단계] | `task_steps.ok=0`을 단계별로 |
| [장비] | 장비 · 명령별 횟수, 성공, 평균 소요(성공만) |
| [장소 대기 · 병목] | 장소별 횟수 · 평균 · 최대 · 합계(합계 큰 순), 로봇별 대기 합계. `aborted` 제외 |
| [robotN 참여 작업] | `--robot` 줄 때만 |

CSV: `tasks.csv`, `steps.csv`, `events.csv`, `equipment.csv`, `waits.csv`(`wait_sec` 포함), `task_robots.csv`.

## 남은 범위

- 진행 중 작업을 재시작 후 이어서 하는 것 (지금은 취소로 닫고 사람이 확인)
- 외래 키 · 오래된 `events` 정리 (시연 규모에선 불필요)
- 여러 관제 · 여러 현장 데이터를 한곳에 모으는 것 (그때는 서버형 DB 검토)

기존 Python import `repair_control.db`, `repair_control.db_report`는 호환 경로다. DB를 직접 초기화해야 하면 관제와 리포트를 끈 뒤 `.db`와 남은 `-wal`/`-shm`을 함께 옮긴다. [재시작 및 조회 검증](TESTING.md)
