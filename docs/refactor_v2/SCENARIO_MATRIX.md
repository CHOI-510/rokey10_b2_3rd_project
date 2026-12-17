# 운영 시나리오

| 흐름 | 실제 호출 | 구현 상태 |
|---|---|---|
| 준비·배정 | Isaac 수납 ACK·관절·하중 + AMCL + scan + MoveTo drive_ready + PickPlace/Detect → RuntimePreflight → RobotHandle.available → Allocator | IMPLEMENTED |
| 소환 | Summon → TimedSummonRunner → ReservationBackend.go → MoveTo/Nav2 → 도착·상태·DB | IMPLEMENTED · 비전·파지 없음 |
| 공구 공급 | WorkRequest → 배정 → toolbox_scan → Detect 정면 스캔·접기 → 예약된 tool_rack → 최신 TF로 seed 변환 → PickPlace → 상부 관측·깊이 인식 → 팔 근접 정렬·파지 → 홈 삽입·안착·접기 → 작업대 이동 → 슬롯 재파지·배치·접기 → 대기/복귀·DB | IMPLEMENTED · pocket 경로 |
| 부품·물품 | WorkRequest → TaskManager.plan_deliver/plan_deliver_manip → 예약 이동 → Detect/PickPlace 또는 ManipTask → 작업대 배치 → 대기/복귀 | PARTIAL · 전구 파지 차단 |
| 회수 | WorkDone/정리 명령 → plan_return 또는 Ops → 작업대 → Detect/PickPlace → 반납·재고·복귀 | PARTIAL · 기존 회수 보존, #111 반환 시험 미이관 |
| 범퍼 | Ops.bumper_request → CooperativeRunner → CooperativeTransport → CoopTaskRunner, 두 대 제어 및 정지 결과 | PARTIAL · 기존 동작 보존, 단독 단계와 회수 미연결 |
| 충전·정지 | park/home → 예약·Nav2. TaskCancel/E-Stop → 액션 취소 → 정지·접기 결과 및 실패·격리 | PARTIAL · 유형별 자동 복구 미완료 |
| 설비 | EquipmentCommand → EquipmentManager 예약·구역 정책 → EquipmentRunner | PARTIAL · 리프트·차량 보존. 지게차 검증 없음 |

모든 실제 Isaac 물리 흐름은 NOT TESTED다. 공구 베이스 이동은 toolbox_supply.py의 예약 경로다. 도착 뒤 근접 정렬은 toolbox_grasp/runtime.py의 기존 TCP Cartesian·관절 IK다. 해당 조작 공정은 직접 cmd_vel과 Dummy Joint XYZ를 사용하지 않는다. 정면 모델 결과는 원 촬영 시점을 유지한 seed다. 상부 정밀 인식은 precision.py의 깊이 평면·연결 성분·PCA이며 OpenCV 호출은 없다. #106·#109·#110 경로를 유지했다. #111은 반환 시험의 검증 근거로만 확인했다.
