# 테스트와 완료 기준

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md) · [2026-12-15 실측 결과](../experiments/pr51_integration/run_20261215_teamlead_robot1/report.md). 통합 연결성은 확인했으며 최종 작업 상태는 `T001 FAILED`다.

## ROS 빌드 전

```bash
cd ~/3rd_project_ws/src/repair_project
./test.sh
```

관제 배정·재고·시나리오·실패·정지, SQLite 재시작·통계·이벤트·WAL, YAML 일관성을 검사한다. 현재 100개.

SQLite 안정화(#20) 테스트: `repair_database/test/test_db.py`(트랜잭션 되돌림 · 중복 작업 번호 거절 · 링크 테이블 조회 · v0 파일 마이그레이션 · 재시작 정리의 대기 닫기 · 기록 실패 시 예외 없음 · 닫은 뒤 쓰기 무시 · 8스레드 동시 쓰기 · 관제가 쓰는 중 리포트 · 손상 파일 격리 · 메모리 DB 대체), `repair_control/test/test_db_stability.py`(접수 트랜잭션 · 기록 실패가 로봇을 실패로 만들지 않음 · 작업 중 DB 닫힘 · 로봇 점유 / 장비 구역 잠금 / 취소 대기 기록 · 같은 창고 두 작업). ROS 인터페이스 빌드 전에는 관제 테스트에서 메시지 stub을 사용한다.

## 전체 빌드와 smoke

```bash
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
cd src/repair_project
./test.sh --smoke
```

한 PC 실행 시 `source ~/3rd_project_ws/src/repair_project/setup_env.sh b local`로 빌드와 환경 설정을 함께 할 수 있다. smoke는 `fake_all`을 GUI 없이 띄우고 자동 CLI로 작업 요청(부품A + 드라이버 · 2대) → 놓고 작업장 옆 대기 → `ASSISTING` → 정비 완료 → 같은 로봇이 회수 → `SUCCESS`를 확인한다. `/tmp/repair_smoke_launch.log`에서 launch 로그를 확인한다. smoke는 기본 fake DB를 초기화한다. 기존 fake launch를 종료하고 기록을 보존하려면 별도 디렉터리를 사용한다.

```bash
smoke_dir=$(mktemp -d)
REPAIR_SMOKE_DIR="$smoke_dir" ./test.sh --smoke
ros2 run repair_database db_report --db "$smoke_dir/repair_fake.db"
```

```bash
ros2 run repair_database db_report --db /tmp/repair_fake.db
ros2 run repair_control db_report --db /tmp/repair_fake.db
```

양쪽 명령이 같은 통계를 출력하고, `--csv`가 CSV 여섯 개(`tasks` · `steps` · `events` · `equipment` · `waits` · `task_robots`)를 생성하는지 확인한다. 같은 창고에 작업을 두 개 연달아 넣으면 [장소 대기 · 병목]에 `stock`이 나온다. `reset_db:=false`로 fake를 재시작하면 기존 재고와 새 작업 순번을 이어서 확인할 수 있다.

## 통합 완료 기준

- [ ] 변경한 YAML이 유효하고 세 PC의 인터페이스와 commit ID가 일치한다.
- [ ] fake smoke 완료 후 실제 기능을 하나씩 교체한다. 주행은 Nav2의 도착·실패·취소, 비전은 base frame 좌표, 팔은 실제 집기·놓기 동작을 확인한다.
- [ ] PC B에서 GUI와 작업자 웹이 동일한 관제 상태를 보여 주고 원하는 작업장 요청·완료가 반영된다.
- [ ] 장비: `fake_all.launch.py equipment:=true` 에서 GUI · 웹 버튼으로 리프트 올리기 · 내리기 · 정지, 차량 입고 → 출고, 지게차 부르기 → 꺼내기 → 내려놓기 → 복귀. 규칙 거절(올라간 리프트로 입고 · 작업 중 출고 등)이 메시지로 뜨는지. **동선 잠금**: 로봇을 `lift_1_tray` 로 소환한 뒤 차량 리프트 1 입고 → 거절 팝업(로봇 이름) · 로봇 충전소 복귀 후 다시 → 이동 중 상단 노란 경고 띠 · 정비구역 「입출고 중」→ 끝나면 「만실」. 웹 화면만은 `?demo=1`. `cli status` 의 [장비] · `db_report` 의 [장비].
- [ ] DB: 관제를 작업 도중 Ctrl+C로 끄고 다시 켜면 그 작업이 「관제 재시작으로 중단」으로 닫히고 경고 알림이 뜨는지. 관제가 켜진 채로 `db_report`가 바로 나오는지. 예전 `~/.ros/repair.db`로 켜도 오류 없이 이어지는지(스키마 v2로 자동 갱신).
- [ ] 장비 Isaac: `real:=lift_1,lift_2` 로 Isaac 리프트가 실제로 오르내리는지 (상엽).

[PC별 통합 절차](MERGE.md) · [장비 검증 명령](EQUIPMENT.md)
