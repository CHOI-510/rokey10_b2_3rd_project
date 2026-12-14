# PR #51 통합 개발 기준

PR #43의 `feat/unified-env-integration` 실행부(`4efe26a`)는 PR #51의 `d0a411e`에서 기존 관제·인터페이스·차량/리프트 구조 위에 통합됐다. `4991f32`는 물체 안착 확인, 협동 정지 결과 확인과 Depth fallback 설정을 보강했다. PR #43의 브랜치와 실험 기록은 통합 이전 근거로 보존한다.

| 구분 | 범위 |
|---|---|
| 코드 통합 완료 | unified 장면·베이스 트레이·세 공구함 Bay, 손목 RGB-D 및 YOLO Detect, 물리 grasp·트레이 전송, CooperativeTransport 브리지 및 Isaac 실행기 |
| 실제 Isaac 확인 | 2026-12-15 robot1 드릴 주행·파지·운반·하역 응답·재인식·회수·공구함 복귀, 마지막 팔 timeout 후 주행 차단 및 FAILED |
| CPU/Fake 검증 | 통합 커밋에 기록된 CPU 107건, coop 15건, observed pick·corridor 확인, 후속 안착 모의 5건. 이전 Fake 사이클 및 GPU 하네스의 Fake Vision은 별도 근거 |
| 구현, 실제 통합 미확인 | 협동 범퍼 양 로봇 관제 전체 사이클과 정지·격리 경로, 분산 PC 및 다중 로봇 이번 기준의 실환경 회귀 |
| 추가 안정화 | 접기 실패의 성공 응답 방지, 드릴 rack 반납 90초 timeout 분석, 하역 및 반납 반복 검증 |
| 후속 개발 | 최종 품목·트레이 형상, MoveIt 및 학습 기반 조작 적용, 전체 장비 자동 시나리오. 별도 RMF 개발은 이 기준의 시험 범위 밖 |

[실측 결과와 한계](../experiments/pr51_integration/run_20261215_teamlead_robot1/report.md) · [실행 매뉴얼](PR51_RUNBOOK.md) · [ROS 계약](INTERFACES.md)

## 실행 계층

```mermaid
flowchart LR
    UI["PC B · GUI / CLI / Web via rosbridge"] --> C["repair_control · FSM / reservations"]
    C --> DB["repair_database · SQLite"]
    C --> V["PC C · repair_vision · Detect"]
    C --> N["PC A · repair_navigation · MoveTo / Nav2"]
    C --> P["PC A · repair_manipulator · PickPlace / CooperativeTransport"]
    C --> E["PC A · repair_equipment · EquipmentTask"]
    I["PC A · Isaac Sim / ROS 2 Bridge"] -->|RGB-D| V
    N <-->|scan, odom, cmd_vel| I
    P <-->|arm and coop command/result| I
    E <-->|equipment command/result| I
```

`repair_bringup` 조합은 각 패키지 실행을 묶는다. `repair_interfaces`가 관제와 ROS 서버의 메시지·서비스·액션 타입을 제공하고 `repair_common`이 이름·로봇·장소·재고 설정을 공유한다. Isaac 경계에서는 표준 메시지와 문자열 브리지를 사용한다. DB는 관제 내부에서 접수·상태와 이벤트를 저장한다. 수동 장비 요청은 장비 관리자 안전 검사와 구역 잠금을 거쳐 액션으로 전달한다.

```mermaid
sequenceDiagram
    participant U as 작업자
    participant C as 관제 FSM
    participant N as MoveTo
    participant V as Detect
    participant P as PickPlace / Isaac
    U->>C: WorkRequest(driver)
    C->>N: 공구함, 정차 확인
    C->>V: 드릴 검출
    C->>P: PICK, 베이스 트레이 적재
    C->>N: 정비구역
    C->>P: PLACE tray, 작업자 책상 하역
    C->>N: 대기 위치
    C-->>U: ASSISTING
    U->>C: WorkDone
    C->>N: 작업자 트레이
    C->>V: 이동된 드릴 재인식
    C->>P: PICK, 베이스 트레이 재적재
    C->>N: 공구함
    C->>P: PLACE rack
    alt 성공 응답
        C->>N: 복귀
        C-->>U: SUCCESS (복귀 완료 시)
    else timeout 또는 반납 실패
        C-->>U: FAILED, 해당 로봇 후속 주행 차단
    end
```

협동 범퍼는 PC A와 B의 `cooperative_transport:=true`로 활성화한다. 관제가 두 로봇과 필요한 예약을 확보하면 `/cooperative_transport`를 호출한다. 브리지는 두 로봇을 MoveTo로 집결시킨 뒤 `/coop_cmd`로 Isaac의 폐쇄사슬 운반을 요청하고 `/coop_result`를 받는다. 종료 뒤 MoveTo로 복귀한다. 취소·실패 시 종결 응답을 확인하며 정지가 미확인된 로봇은 관제에서 격리한다. 단독 폴백은 기본 비활성이다. [협동 실행 계층](../isaacpjt/repair_shop/coop/README.md)
