# 테스트와 완료 기준

최종 통합의 빌드·지도·관제 E2E 검증 현황은 [최종 통합 검증 기록](handoff/FINAL_DEMO_VALIDATION.md)에 있습니다.

> 기준: main `17dd8f8` (#105 병합). 기능별로 어디까지 검증됐는지는 [로드맵 「지금까지」](ROADMAP.md#지금까지)에 근거와 함께 모은다. [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md) · [PR #51 2026-12-15 실측 결과](../experiments/pr51_integration/run_20261215_teamlead_robot1/report.md)(통합 연결성 확인, 최종 작업 상태 `T001 FAILED`).

## ROS 빌드 전

```bash
cd ~/3rd_project_ws/src/repair_project
./test.sh
```

관제 배정·재고·시나리오·실패·정지, SQLite 재시작·통계·이벤트·WAL, YAML 일관성, 협동 운반 예약, 장비 구역 를 검사한다. 테스트 수는 계속 늘어나므로 문서에 고정하지 않는다. 실행한 커밋과 통과 개수는 실험 기록(`experiments/`)이나 PR 본문에 남긴다.

| 범위 | 주요 테스트 파일 |
|---|---|
| 신규 품목 7종 (#63 · #75) | `operations/repair_control/test/test_new_items.py`(재고 0 등록 · 품목별 운반 → 반납/소모 FSM · 그리퍼+흡착 혼합 요청 분리 · 집기 실패 시 재고 복구), `repair_common/test/test_config.py`(7종 설정 · 장착 일치), `operations/repair_database/test/test_db.py`(옛 `tool_set_a/b` 재고 이관) |
| 이기종 배정 (#59) | `operations/repair_control/test/test_allocator.py` |
| RMF L1 · L2 (#55) | `extensions/repair_openrmf/test/test_rmf_backend.py` · `extensions/repair_openrmf/test/test_rmf_ledger.py` |
| RMF L3-A (#60 · #70) | `extensions/repair_openrmf/test/test_rmf_lane_ack.py` · 기본 관제 구역 예약 테스트 |
| RMF L3-B (#62 · #72) | `test_rmf_bid.py` |
| RMF L3-C (#61) | `test_rmf_cooperative.py` · `test_cooperative_reservations.py` |
| MoveTo 모드 | `robotics/repair_navigation/test/test_move_to_modes.py` |


SQLite 안정화(#20) 테스트: `operations/repair_database/test/test_db.py`(트랜잭션 되돌림 · 중복 작업 번호 거절 · 링크 테이블 조회 · v0 파일 마이그레이션 · 재시작 정리의 대기 닫기 · 기록 실패 시 예외 없음 · 닫은 뒤 쓰기 무시 · 8스레드 동시 쓰기 · 관제가 쓰는 중 리포트 · 손상 파일 격리 · 메모리 DB 대체), `operations/repair_control/test/test_db_stability.py`(접수 트랜잭션 · 기록 실패가 로봇을 실패로 만들지 않음 · 작업 중 DB 닫힘 · 로봇 점유 / 장비 구역 잠금 / 취소 대기 기록 · 같은 창고 두 작업). ROS 인터페이스 빌드 전에는 관제 테스트에서 메시지 stub을 사용한다.

## PR #105 검증 기록

[PR #105](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/105)의 분리 구현 `6aa3b1d`에서 기본 관제 회귀 256건, 확장 회귀 118건, RMF 제외 11개 패키지 빌드, RMF 미설치 관제 import 및 Fake smoke가 통과했다. 후속 `6dc4e37`은 `setup_env.sh` 문법과 빌드 분기를 확인했다. 이후 main 전체에 대한 재실행 결과는 없다. 실제 RMF/Isaac 통합과 ON/OFF 정량 비교는 미검증이다.

확장 회귀는 저장소 루트에서 `python3 -m pytest -q extensions/repair_openrmf/test`로 실행한다.

## 전체 빌드와 smoke

```bash
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-ignore repair_openrmf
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
- [ ] 장비: `fake_all.launch.py equipment:=true` 에서 GUI · 웹 버튼으로 리프트 올리기 · 내리기 · 정지, 차량 입고 → 출고. 규칙 거절(올라간 리프트로 입고 · 작업 중 출고 등)이 메시지로 뜨는지. **동선 잠금**: 로봇을 `lift_1_tray` 로 소환한 뒤 차량 리프트 1 입고 → 거절 팝업(로봇 이름) · 로봇 충전소 복귀 후 다시 → 이동 중 상단 노란 경고 띠 · 정비구역 「입출고 중」→ 끝나면 「만실」. 웹 화면만은 `?demo=1`. `cli status` 의 [장비] · `db_report` 의 [장비].
- [ ] DB: 관제를 작업 도중 Ctrl+C로 끄고 다시 켜면 그 작업이 「관제 재시작으로 중단」으로 닫히고 경고 알림이 뜨는지. 관제가 켜진 채로 `db_report`가 바로 나오는지. 예전 `~/.ros/repair.db`로 켜도 오류 없이 이어지는지(스키마 v10으로 자동 갱신, 옛 `tool_set_a/b` 재고는 `toolbox_A/B`로 이관).
- [ ] 신규 품목: 재고 보충 뒤 GUI · 웹에서 공구상자 · 소모품은 robot1 · robot2 만, 재고박스 소 · 대는 robot3 · robot4 만 지정 목록에 나오고, 맞지 않는 로봇을 CLI 로 지정하면 「배정 불가」로 거절되는지. Isaac 전체 경로는 품목별 비전 및 파지 지원 범위에 맞춰 확인한다.
- [ ] RMF: 단계별 확인 절차와 기록 위치는 [RMF 실행](../repair_openrmf/RMF_RUNBOOK.md).
- [ ] 장비 Isaac: `real:=lift_1,lift_2` 로 Isaac 리프트가 실제로 오르내리는지 (상엽).

[PC별 통합 절차](MERGE.md) · [장비 검증 명령](EQUIPMENT.md)
