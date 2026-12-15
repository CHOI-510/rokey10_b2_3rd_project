# 작업장 세션 (경량) · control_node 가 채움
string session_id
string workplace
string state          # IDLE | WAITING | MAINTENANCE_DONE | CLEANUP
string[] robots       # 작업장에서 대기 중인 로봇
string[] handoffs     # 인계 원장 (품목 ID)
bool maintenance_done
string[] task_ids
