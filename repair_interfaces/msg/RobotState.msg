# 로봇 1대(주행 + 팔 세트)의 상태 · control_node 가 판단해서 채움
uint8 CHARGING=0    # 충전소 대기 = 배정 가능 (배터리 기준 이상일 때만)
uint8 MOVING=1
uint8 DETECTING=2
uint8 PICKING=3
uint8 PLACING=4
uint8 WAITING=5     # 작업자 옆 대기 / 소환 위치 대기
uint8 BLOCKED=6     # 버벅임: 충돌 방지 대기, 진행 없음, 위치 상실
uint8 FAILED=7      # 재시도 초과 · 기능 이상 · 작업자 확인 필요
uint8 ESTOP=8       # 비상정지
uint8 YIELDING=9    # 양보 중: 차량 동선에서 대피 · 작업 일시정지 (2차 대피 로직 · 지금은 값만)
uint8 WAIT_OPERATOR=11 # 실패 단계 작업자 확인 대기
uint8 OFFLINE=10    # 연결 없음: 주행 또는 팔 액션 서버가 안 보임 (화면 표시용 · 관제 내부 상태는 유지)

string robot_id     # "robot1" ~ "robot4"
uint8 state
float32 battery     # 0 ~ 100 (%)
float64 x           # 현재 위치 (map)
float64 y
float64 yaw
string location     # 마지막으로 도착한 장소 이름 (locations.yaml)
string task_id      # 없으면 ""
string hardware     # gripper | suction
string control      # NAVIGATION | MANIPULATION | COOPERATIVE | STOPPED | QUARANTINED
string camera       # 보여줄 카메라: nav_cam | wrist_cam | "" (없음)
string role         # carrier | cleaner | leader | follower | assist_gripper | assist_suction | ""
string session_id   # 작업장 세션 · 없으면 ""
