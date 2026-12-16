# System V2 실행 구조

`repair_bringup`이 프로세스와 호스트 역할을 선택한다. 도메인별 소스 디렉터리는 MIGRATION_MAP을 따르며, ROS 이름과 인터페이스 정의는 기존 계약을 사용한다. 기본 이동 백엔드는 reservations + Nav2다. Open-RMF는 선택 패키지다. Voice와 MoveIt은 확장 지점이며 구현 상태는 NOT IMPLEMENTED다. 별도 URDF 원본 패키지는 미확보다.

| 경계 | 운영 계약 |
|---|---|
| GUI·Web → 관제 | 기존 WorkRequest, TaskCancel, WorkDone 서비스와 상태 구독 |
| 관제 → 주행 | 로봇별 MoveTo 액션과 예약. 정차 상태를 확인한 뒤 조작 요청 |
| 관제 → 팔 | PickPlace, 설정에 따라 ManipTask 액션. Isaac 경계는 기존 arm_cmd/reply 프로토콜 |
| 관제 → 조작 비전 | 기존 Detect 서비스. 로봇별 손목 RGB-D 묶음과 촬영 시점 TF를 사용해 해당 base_link의 PoseStamped 반환 |
| 관제 → 설비·DB | 기존 EquipmentCommand, 장비 브리지 및 SQLite 기록 |
| Isaac 앱 | 앱 하나, World 하나. 로봇 컨텍스트별 실행기와 통합 스텝 루프 |
| Standalone | ROS 테스트 클라이언트가 운영 Detect/PickPlace에 요청. 실행 중인 Isaac 및 해당 서버를 사용 |

`repair_common/config/assets.yaml`은 에셋 경로와 크기, 원본 커밋, 해시를 보관한다. Isaac 인스턴스 YAML은 Prim 바인딩을 보관한다. 스폰 위치와 하드웨어는 Common 로봇의 홈과 장소 설정에서 계산한다. 스폰 yaw는 장소 YAML에 기록된 1.571 rad를 사용하며 기존 Isaac의 1.570796 rad와의 차이는 0.000204 rad다.

공구상자 공급의 정면 스캔과 예약된 접근 위치 사이에서는 #110의 최신 TF 변환을 사용한다. 관측·파지는 통합 앱의 기존 실행 단계다. 손목 브리지의 관측 관절 분기와 선반·트레이·작업대별 전체 프로파일은 후속 범위다. 현재 스킬 실행기는 기존 작업 수명주기를 보존하며, 공통 start/step/cancel/result 계약의 전체 전환은 미완료다.

LiDAR, MPPI, 로컬·글로벌 코스트맵의 기존 주행 설정을 유지했다. 구성상 LiDAR 장애물 마킹 범위는 8 m, 레이 트레이스는 10 m다. 물리 장애물 선제 회피와 궤적 자연스러움은 이 숫자로 판정할 수 없어서 미검증이다. 전방 및 CCTV 카메라의 추론 모델은 MODEL MISSING이다. 기존 카메라 발행 경로는 유지한다.
