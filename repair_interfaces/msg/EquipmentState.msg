# 장비 1대(리프트 · 차량)의 상태 · control_node 가 채움 · equipment.yaml 키 = equipment_id
uint8 IDLE=0        # 명령 받을 수 있음
uint8 BUSY=1        # 명령 실행 중
uint8 FAILED=2      # 마지막 명령 실패 · 다음 명령은 받음
uint8 OFFLINE=3     # 장비 액션 서버 없음

string equipment_id # "lift_1" "lift_2" "car_1" …
string label        # 화면 표시 이름
string kind         # lift | vehicle
uint8 state
string position     # lift: lowered | raised | moving | unknown · vehicle: parking_N | lift_N
string command      # 실행 중 · 마지막 명령 (예: "raise", "enter lift_1")
string phase        # 장비 서버 피드백
string message      # 마지막 결과 · 거절 이유
