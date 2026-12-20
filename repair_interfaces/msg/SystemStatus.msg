# control_node → GUI (PyQt · 웹) · /control/status · 2 Hz
builtin_interfaces/Time stamp
bool estop
RobotState[] robots
TaskState[] tasks
LocationState[] locations
InventoryItem[] inventory
EventEntry[] events          # 최근 알림 (오래된 것 → 최신)
EquipmentState[] equipment   # 리프트 · 차량 (equipment.yaml 순서)
BayState[] bays              # 정비구역별 차량 · 리프트 · 작업
SessionState[] sessions      # 작업장 세션
QueueEntry[] queue           # 로봇 부족 대기열
OperatorRecovery[] operator_recoveries
Capability[] capabilities    # 실행부 기능 준비 여부
string[] zone_locks          # "구역=보유자" (차량 · 범퍼 · ASSIST 구역 잠금)
string[] evacuations         # "로봇: 원래자리 → 대피처 (작업)" 대피 중
string[] coop_pairs          # "작업: Leader+Follower (작업유형)" 협동·ASSIST 쌍

# 누적 통계 (DB 기준 · 끝난 작업만)
uint32 tasks_done
uint32 tasks_success
uint32 tasks_failed
float32 success_rate         # 0 ~ 1 (취소 제외)
float32 avg_task_sec         # 성공 작업 평균 소요시간 (요청 → 회수 완료)
