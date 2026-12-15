"""L3-B 혼합 하드웨어 (SUCTION=robot2): 그리퍼 품목은 robot1 만 입찰, 흡착 로봇만 남으면 거절. 인자: mode DB경로."""
import json, sqlite3, sys, time
import rclpy
from repair_interfaces.msg import SystemStatus, ItemRequest, TaskState
from repair_interfaces.srv import TaskCancel, WorkRequest

mode, db = sys.argv[1], sys.argv[2]
rclpy.init(); node = rclpy.create_node('probe_l3b_hw')
seen = {'robots': {}, 'tasks': {}}
def status(m):
    seen['robots'] = {r.robot_id: r for r in m.robots}; seen['tasks'] = {t.task_id: t for t in m.tasks}
node.create_subscription(SystemStatus, '/control/status', status, 10)
def wait(pred, sec=150):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if pred(): return True
    return False
def call(kind, name, req):
    c = node.create_client(kind, name); assert c.wait_for_service(timeout_sec=30), name
    f = c.call_async(req); wait(f.done, 20); return f.result()
def request(item, wp):
    return call(WorkRequest, '/work/request', WorkRequest.Request(items=[ItemRequest(item=item, count=1)], workplace=wp))
def task(tid): return seen['tasks'].get(tid)
def robots_of(tid): t = task(tid); return list(t.robots) if t else []
def log(**kw): print('RESULT', json.dumps(kw, ensure_ascii=False), flush=True)
def idle(): return all(not r.task_id for r in seen['robots'].values())
def cancel(tid):
    call(TaskCancel, '/work/cancel', TaskCancel.Request(task_id=tid))
    return wait(lambda: getattr(task(tid), 'state', None) == TaskState.CANCELED, 300) and wait(idle, 300)

wait(lambda: len(seen['robots']) >= 2, 60); wait(lambda: False, 20)
for i in range(3):
    a = request('driver', 'lift_1'); wait(lambda: robots_of(a.task_id), 60)
    b = request('wrench', 'lift_2')                                   # 유휴는 흡착 로봇뿐 → 거절
    log(case='mixed', i=i, first=robots_of(a.task_id), second_accepted=b.accepted, second_message=b.message)
    log(case='mixed_cancel', i=i, idle=cancel(a.task_id))
    wait(lambda: False, 3)
# 0.5 s 간격: 둘 다 접수 시점엔 유휴 그리퍼 1대 → 두 번째는 앞 입찰 뒤 0대 → 거절(CANCELED)
a = request('driver', 'lift_1'); wait(lambda: False, 0.5); b = request('wrench', 'lift_2')
ended = wait(lambda: getattr(task(b.task_id), 'state', None) == TaskState.CANCELED, 60) if b.accepted else True
log(case='mixed_gap', first=robots_of(a.task_id), second_accepted=b.accepted, second=robots_of(b.task_id),
    second_ended=ended, second_step=getattr(task(b.task_id), 'step', '') if b.accepted else b.message)
log(case='mixed_gap_cancel', idle=cancel(a.task_id))
con = sqlite3.connect(db)
log(case='db', ledger=con.execute("select robot_id,request_type from rmf_requests where request_type='dispatch_task_request'").fetchall())
node.destroy_node(); rclpy.shutdown()
