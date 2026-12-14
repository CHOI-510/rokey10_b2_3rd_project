# 정비소 시스템 아키텍처

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

`repair_bringup`이 PC별 ROS 프로세스를 실행한다. 소스 경로는 `~/3rd_project_ws/src/repair_project`이며 빌드 결과는 `~/3rd_project_ws/{build,install,log}`에 생긴다.

| 실행 위치 | 담당 | 구성 |
|---|---|---|
| PC A · Isaac GPU | 상엽(환경·장비), 우현(주행), 지환(팔) | 별도 Isaac 런타임, 로봇별 MoveTo 및 PickPlace 서버, Nav2와 선택 협동 운반 브리지 |
| PC B · 관제 | 은정 | 관제, 프로세스 내부 SQLite, PyQt GUI, 선택 실행 rosbridge 및 정적 웹 |
| PC C · 비전 | 지환 | 로봇 4대 공용 Detect 서버 하나 |
| PC A/B/C 공통 | 은정 | generated interfaces, 공통 이름·설정, bringup launch |

1. GUI·웹·CLI가 품목과 작업장을 관제에 요청한다. 관제는 가용 로봇과 재고를 확인하고 작업을 배정한다.
2. 관제는 설정에 따라 장소를 예약하고 이동 → 감지 → 집기 → 트레이 배치를 수행한다. 운반 로봇은 작업장 옆 대기 칸에서 기다리고 작업은 `ASSISTING`에 들어간다 (`after_deliver: stay` · 축소판 `return` 은 복귀).
3. 작업자가 정비 완료 신호를 보내면 대기하던 같은 로봇이 폐부품 회수, 공구 반납 및 복귀를 진행한다 (`return` 모드는 가용 로봇을 다시 배정). 관제는 처리 결과를 상태 토픽에 내보내고 DB에 기록한다.
4. Isaac은 센서와 구동에 표준 ROS 메시지를 사용하는 구조다. Nav2와 팔·비전 서버가 시뮬레이터와 관제 사이를 연결한다. PR #51은 unified 장면, 손목 RGB-D, YOLO Detect, 실제 물리 파지와 트레이 전송, 협동 운반 실행기를 기존 구조에 결합한다.

## 저장소 경계

관제의 `Inventory`, `TaskManager`, `EventLog`와 FSM이 작업과 운영 정책을 결정한다. `repair_database`는 같은 프로세스의 Python API로 저장·복원·집계를 담당한다. GUI와 웹은 ROS 상태·서비스를 이용하고, 브라우저는 rosbridge를 경유한다. [저장 구조](DATABASE.md) · [ROS 계약](INTERFACES.md)

## 이동과 장비

현재 기본 경로는 `reservations` 백엔드와 로봇별 `MoveTo`다. 향후 외부 `repair_rmf` 저장소의 nav graph·fleet adapter가 기존 MoveTo를 호출하도록 연결할 예정이다. `RmfBackend.go()`는 현재 오류를 기록하고 실패를 반환한다.

리프트 1 · 2 · 지게차 · 차량은 관제의 `EquipmentManager`가 GUI · CLI 수동 명령을 검사(동시 1건 · 비상정지 · 리프트-차량 안전 규칙)한 뒤 장비별 `EquipmentTask` 서버(fake 또는 Isaac bridge)를 부른다. 로봇 배정 대상이 아니며 시나리오와 자동 연동은 2차 이후다. [장비](EQUIPMENT.md)

차량 · 지게차는 Nav2 없이 정해진 경로로 움직이고 로봇을 피하지 않으므로, 관제가 동선 구역(`locations.yaml` `zones` · `equipment.yaml` `routes`)을 잠근다. 잠금은 장소 예약(`reservations.py`)과 같은 락에서 처리해 로봇 예약과 겹치지 않는다. 구역에 로봇이 있으면 명령을 거절하고(GUI · 웹 팝업), 잠긴 동안 로봇은 wait 지점에서 기다린다. Open-RMF 로 가면 구역 = lane closure · 대피 자리 = holding point 로 옮긴다.
