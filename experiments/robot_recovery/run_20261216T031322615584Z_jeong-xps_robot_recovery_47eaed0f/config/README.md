# repair_control · 관제

> 기준: main (2026-12-16 · #93 머지 후). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC B. 작업 요청, 완료·취소, 소환, 재고 조정과 비상정지 서비스를 받는다. GUI·웹·CLI에는 `/control/status`를 발행하고 주행·팔·비전에 작업을 요청한다. [인터페이스](../docs/INTERFACES.md)

`allocator.py`는 품목의 `requires`(gripper · suction)와 로봇의 `hardware`가 같은 대기 로봇 중에서 배정하고(맞지 않으면 「배정 불가」로 거절), `task_manager.py`, `scenario_fsm.py`는 작업 상태와 실행을 관리한다.
`inventory.py`, `events.py`는 재고와 알림 정책을, `equipment.py`는 리프트 · 차량 수동 조작(`/equipment/command`)을 담당한다.
`reservations.py`는 장소 예약과 **장비 동선 구역 잠금**(차량이 움직이는 동안 로봇 진입 금지 · 로봇이 있으면 장비 명령 거절)을 같은 락으로 처리한다. [장비 · 동선 잠금](../docs/EQUIPMENT.md#동선-잠금-차량) `repair_database`는 관제가 전달한 내용을 저장한다.

```bash
ros2 launch repair_bringup pc_b.launch.py gui:=false
ros2 run repair_control cli status
ros2 run repair_control cli request part_A driver
ros2 run repair_control cli done T001  # 실제 반환된 작업 ID 사용
```

`db_path` 인자로 운영 DB 경로를 바꿀 수 있다. fake_all은 같은 관제를 fake 주행·팔·비전 및 별도 SQLite 파일과 실행한다.
기본 이동은 `reservations`다. `move_backend:=rmf` 는 같은 예약을 잡은 뒤 주행만 Open-RMF 에 맡긴다(`rmf_backend.py` · L1 · L2). `rmf_zone_lanes`(L3-A 구역 → lane closure), `rmf_allocator:=rmf_bid`(L3-B 입찰 배정), `rmf_cooperative`(L3-C 협동 집결)도 이 백엔드에 있다([RMF 실행](../docs/RMF_RUNBOOK.md)). 장비 Action은 현재 관제 시나리오에 자동 연결되어 있지 않다(수동 조작만).
신규 품목 7종은 같은 FSM 으로 운반하며, 공구상자 A · B 는 공구정리대로 반납, 나머지는 소모품이라 회수 없이 출고로 끝난다(`test/test_new_items.py`).

완료 기준은 배정·예약·실패·취소·정지 테스트, 운반 → 정비 완료 → 회수 → 성공 smoke, 이력 기록이다. [테스트](../docs/TESTING.md)

## 1차 목표 (12/14) · 은정

> 12/14 기준 기록이다. 지금 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지).

0.5차 영상에서 나온 것 포함.

- [x] **작업장 옆 대기 모드** (원래 설계 · 12/12 반영): 놓은 뒤 작업장 대기 칸(`workplaces.*.park`)으로 가서 WAITING · 로봇 유지 → 정비 완료 시 재배정 없이 같은 로봇이 회수. `locations.yaml` 의 `scenario.after_deliver: stay` (0.5차 축소판은 `return`). 운반 실패 · 취소 시 대기 칸 로봇도 충전소로
- [x] 로봇별 AMCL 초기 위치 = 그 로봇 충전소 (`robot.launch.py` 가 nav2_params 사본을 만듦) · `pc_a.launch.py robots:=robot1,robot2`
- [x] 관제 재시작 시 미완료 작업 정리 (12/12 · 시작할 때 DB 에 끝나지 않은 작업을 CANCELED 「관제 재시작으로 중단」으로 닫고 경고 알림 · 통계에 들어감)
- [x] PICK 재시도 간격 · 재인식 (12/12 · 실패 후 `pick_retry_sec`(기본 2 s) · 2회차는 2배 기다렸다가 인식부터 다시 · 인식 실패/집기 실패 구분 로그 · 기다리는 중에도 취소 · 비상정지 즉시)
- [x] 연결 없는 로봇 OFFLINE 표시 (12/12 · 주행 또는 팔 액션 서버가 안 보이면 「연결 없음」 · 표시만)
- [x] 차량 동선 구역 잠금 · 거절 팝업 · 경고 띠 · 정비구역 공실/만실 (12/12)
- [x] 배터리 모델 · `robots.yaml` 1차 값 (12/12 · 이동 0.05 %/s ≈ 33 분 · 충전 0.10 %/s · 자동 배정 기준 밑으로 떨어지면 / 다시 회복하면 알림 1번)
- [x] SQLite 안정화 (#20 · 12/12 · 작업 등록 + 재고 차감 한 트랜잭션 · 작업별 품목 · 로봇 테이블 · 장소 대기 `waits` 기록(병목 측정) · DB 기록 실패가 로봇 작업을 실패로 만들지 않음 · 손상 파일 격리 / 메모리 DB 대체 · 스키마 자동 갱신, 현재 v9) → [docs/DATABASE.md](../docs/DATABASE.md)
- [ ] 재고 최소치 알림 (driver 0 / min 1 인데 알림 없음)
- [ ] 완료 기준: `./test.sh --smoke` + 통합 장면 2대 동시 시나리오 · GUI 와 웹 상태 일치

실행 순서 · 다른 파트 할 일: [docs/MERGE.md 「1차」](../docs/MERGE.md)

- 1차 규칙: **정비구역당 진행 중 작업 1건** (같은 구역 두 번째 요청은 거절). 그래도 대기 칸이 남의 것이면 그 로봇은 대기 대신 복귀하고 회수는 재배정 (교착 방지).

## 1차 이후

장비 · 정비구역 연동(완료) → 동선 자동 대피(로봇 `YIELDING` · 대피 자리 · 복귀) → 입고 → 정비 → 출고 한 흐름 · 페어 작업(협동 A) · 관제 비전 알림 · `move_backend:=rmf`(L1~L3 구현, Fake 까지 확인). [로드맵](../docs/ROADMAP.md)

## 로봇별 수동 Recovery

`/control/status`의 로봇별 상태·제어권·작업 ID·마지막 도착 장소·map 좌표를 먼저 확인한다. `FAILED` 로봇을 현장에서 확인한 작업자만 베이스 정지, 팔 안전 자세, 적재물/보닛의 안전을 명시적으로 승인하고 `/robot/recovery`를 호출할 수 있다. 서비스는 검증 후 기존 `/robot/summon` 실행 경로를 재사용해 지정 장소로 이동을 시작한다. `ESTOP`, 비온라인, 작업 중, 격리/보유물, 미승인 장소, non-FAILED 상태는 거절한다. Recovery는 격리 해제나 비상정지를 수행하지 않는다. 격리된 로봇은 기존 `RELEASE` 작업자 확인 절차를 먼저 거친다.

```bash
ros2 run repair_control cli status
ros2 run repair_control cli recover robot1 charge_A --confirm-physical-safe
```

GUI의 **소환** 탭에서 로봇과 목적지를 선택하고 **FAILED 로봇 안전 복구**를 누르면 물리 상태를 재확인한다. Recovery는 이동 완료가 아니라 이동 시작 접수 응답을 돌려준다. 최종 상태와 위치는 `/control/status`에서 확인한다. RMF fleet adapter의 별도 API는 필요하지 않으며, adapter 모드에서도 기존 MoveTo 계약을 통해 이동한다.
