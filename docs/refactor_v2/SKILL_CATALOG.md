# 공정 계약

실행: ./run.sh standalone --plan FILE --tray-profile pocket --domain 217 --headless. Live는 --live를 붙인다.

| 단계 키 | 실제 호출 및 계약 | 상태 |
|---|---|---|
| home, stow | SkillExecutor → ArmMotion. 공통 목표 각도와 도달 ACK 필수 | IMPLEMENTED |
| front_scan | Observation → WristCamBridge. 안정 RGB-D와 접기 확인 | IMPLEMENTED |
| front_recognize | Live Detect. item → base_link의 모델 검출 seed, 가중치 없으면 MODEL MISSING | IMPLEMENTED |
| precision_observe, precision_recognize, near_align | ToolboxPick의 공유 관측·precision.py·접근 단계. 선행 단계 실패 시 계속 실행하지 않음 | IMPLEMENTED |
| grasp, tray_load, tray_retrieve | arm_skills 및 ToolboxPick/tray_insert. 적재·재파지는 이전 실제 단계 상태 필요 | IMPLEMENTED |
| workbench_place, workbench_retrieve | 배치는 preset과 실제 파지 상태, 회수는 기존 파지와 관측 pose | PARTIAL · 작업대 전용 관측 미완료 |
| recovery | SkillExecutor 수납. 하중 남으면 거절 | PARTIAL |
| 범퍼 개별 관측·파지·운반·배치 | 기존 CoopTaskRunner/CooperativeTransport 사용 | NOT IMPLEMENTED · 공정별 단독 실행 |

Replay 입력은 pose_base [x,y,z,yaw] (m, rad)다. Live는 Replay 입력을 거절한다. fixture의 item, world_xyz_m, yaw_rad는 명시적으로 배치한 물체이며 실제 파지·안착의 근거가 아니다. 적재·배치는 선행 단계가 만든 상태를 요구한다. 제어권은 로봇별 SkillExecutor가 관리한다. Toolbox 단계는 명령에 최대 240 wall s, 계획은 600 wall s 제한을 적용한다. 단독 시험 취소는 시뮬레이터 종료, 운영 취소는 Action과 Stow ACK 경로다. GPU 검증은 NOT TESTED다.
