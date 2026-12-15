# 알림 1건 (재시도 · 대기 · 비상정지 · 실패 …) · DB events 테이블과 같은 내용
float64 stamp       # unix time (s)
string level        # "info" | "warn" | "error"
string robot_id     # 없으면 ""
string task_id      # 없으면 ""
string message
string category   # control | rmf | inventory | camera | zone | evacuation | task | "" (필터용)
