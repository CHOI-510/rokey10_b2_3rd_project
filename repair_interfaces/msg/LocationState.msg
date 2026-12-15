uint8 EMPTY=0
uint8 OCCUPIED=1    # 로봇이 있거나 가는 중 (예약)
uint8 BLOCKED=2     # 상태 이상

string name         # locations.yaml 의 이름
uint8 state
bool provisional   # 임시 좌표 (real_mode 에서 이동 거절)
string robot_id     # 점유 로봇 (없으면 "")
