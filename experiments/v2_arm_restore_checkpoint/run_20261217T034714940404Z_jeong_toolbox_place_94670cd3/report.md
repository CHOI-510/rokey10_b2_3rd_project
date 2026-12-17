# 후속 이식 기준과 작업대 이동 물리 시험

| 기능 | 원본 성공 근거 | V2 모듈 및 시퀀스 차이 | 이번 이식 및 물리 결과 |
| --- | --- | --- | --- |
| 공구상자 작업대 배치 | #114 `4b35ef5` 7/9, `23286fb`는 배치를 바꾼 boxes·mixed 2/2 | `arm_skills/worker_tray.py`와 `worker_tray_base.py`. 원본 독립 빈자리 스캔·배치에 V2 예약·Nav2 이동 및 Pocket 재파지가 선행 | 코드 추가 없음. 관제 T001의 Pocket 적재·수납 후 작업대 이동 FAIL. 배치 NOT TESTED |
| 공구상자 회수 | #111 `127f799` 상당 작업 트리의 독립 A+B 적재·하역 PASS. 이후 `97f50e5` 직접 이동 물리 미검증 | `operations/repair_control/repair_control/ops.py`, `toolbox_grasp/runtime.py`, `standalone_plan.py`. 원본 장거리 순간이동 시험과 V2 예약 이동·실제 관측 경로가 다름 | 이식 및 물리 NOT TESTED |
| 흡착 S/L | #67 `6553e7b713` 이력 기준. 원본 결과는 L 트레이, S 손 운반 성공 및 S 트레이 실패. #79 `a0787ea0da`는 다중 적재 추적 기준이며 실행별 최종 성공 SHA 미확정 | `arm_skills/suction_transfer.py`, `suction/multibox_workflow.py`. 독립 시험의 지정 물체와 V2 검출·자동 배정·수납 계약을 대조해야 함 | 이식 및 물리 NOT TESTED |
| 엔진오일·워셔액 | #121 `c335dc8` 상당 dirty 작업 트리에서 1–3층 7/7, 작업자 Tray1 안착 | `retail_grasp/retail_runtime.py`, `retail_place.py`, `bridges/skill_registry.py`. 원본 층별 인식과 정차 경로에 비해 현재 V2는 기록된 상공 자세를 받는 로컬 replay 경로 | 이식 및 물리 NOT TESTED |
| 전구박스 | #121·#123에서 성공 SHA 확인되지 않음. #123은 다른 작성자이며 전구 지령 0회 | `bridges/skill_registry.py` 단계에서 그리퍼 개구폭 제한으로 거절 | 이식 및 물리 NOT TESTED |
| 범퍼 협동 | #74 전체 운반 PASS `832c28a`, 이후 `f91aaac5d1`은 파지·들기만 확인 | `coop_task_runner.py` 및 협동 브리지. 원본 독립 AI+마커 시험과 운영 예약 및 제어권은 별도 검증 대상 | 이식 및 물리 NOT TESTED |
| 주행 | #113 제출 `b231132d4c19715ebda8375532249d04528fa0e1`은 최종 HEAD 물리 미검증. #117·#119·#120 기준 및 범위는 NAVIGATION_HANDOFF.md 참조 | `repair_navigation`의 MoveTo, Drive Gate와 Collision Monitor. 이번 실행은 baseline으로 선택 확장 미시험 | 스캔 위치 이동 PASS, 적재 후 작업대 이동 FAIL. 소스 변경 없음 |

Isaac 5.1, RTX 2060, robot1 headless, 작업자 보행 OFF, Fast DDS 도메인 217, 별도 DB. 기준 SHA는 metadata.json 참조. 실제 운영 요청 `ROS_DOMAIN_ID=217 ./run.sh scenario toolbox_supply --item toolbox_A`를 READY 이후 1회 실행했다. 런처 재현은 commands.sh 참조. 검출 신뢰도 0.886, 지원 마스크 938 px, 접근 오차 0.040 m 및 0.012 rad, PhysX 상승 0.101 m, 해제 후 기울기 0.1°. 이어 작업은 lift_1_tray 이동으로 전환됐다. Nav2에서 Failed to make progress가 두 번 기록됐으며 관제는 운반 실패를 반환했다. 정차 상태 및 충돌 여유는 N/A. 도메인 217에서 비상정지 ON을 확인하고 종료했다.

재개 시 이 로그에서 적재 직후 인계와 local costmap/진행 실패를 먼저 대조한다. 배치 물리는 작업대 시작 위치와 실제 적재 상태를 확인할 수 있는 독립 단계로 분리할 수 있다. 원본 로그·DB·마지막 상태는 호스트 로컬 /tmp/v2_resume 약 5 MiB에 있다. 공유 저장소에는 검토한 메타데이터와 재현 명령을 보존했다.
