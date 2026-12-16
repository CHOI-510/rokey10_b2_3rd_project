# repair_interfaces · ROS 2 계약

> 기준: main (2026-12-16 · #93 머지 후). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC A/B/C 공통 빌드. `msg/`는 상태와 품목(RobotState · TaskState · LocationState · InventoryItem · EventEntry · **EquipmentState · BayState** · SystemStatus)을, `srv/`는 관제 명령(WorkRequest · WorkDone · TaskCancel · Summon · **RobotRecovery** · InventoryAdjust · **EquipmentCommand**)과 Detect를, `action/`은 MoveTo·PickPlace·EquipmentTask·**CooperativeTransport**를 정의한다. ROS 이름과 실제 입출력은 [인터페이스 표](../docs/INTERFACES.md)에 정리했다.

```bash
colcon build --packages-select repair_interfaces
source install/setup.bash
ros2 interface show repair_interfaces/srv/WorkRequest
ros2 interface show repair_interfaces/srv/RobotRecovery
ros2 interface show repair_interfaces/action/EquipmentTask
```

`MoveTo` 에는 `string mode`(`TRANSIT` · `WAIT` · `FINAL`, 빈 값 = `FINAL`)가 있다. 액션 타입 해시가 바뀌었으므로 MoveTo 를 쓰는 노드(관제 · 주행 서버 · 협동 브리지 · RMF adapter)는 같은 정의로 다시 빌드한다. `CooperativeTransport` 는 관제 → 협동 브리지의 앞 범퍼 2대 운반 액션이다.

`RobotState` 는 12/12 에 `YIELDING=9`(양보 중 · 2차 대피용 · 지금은 값만) · `OFFLINE=10`(연결 없음 · 관제가 표시)을 뒤에 추가했다 (기존 0~8 그대로).

fake와 real 서버가 같은 정의를 사용한다. 인터페이스 변경은 은정 리뷰 및 공지 후 모든 PC에서 재빌드한다. 완료 기준은 정의 생성, 양쪽 노드 간 goal·response 교환, 기존 smoke 통과다. Isaac은 표준 ROS 메시지를 사용한다.
