"""L3-B Fake 2대 (l3a kit/probe.py 형식). 인자: mode(rmf_bid|own) DB경로 반복수."""
import json, sqlite3, sys, time
import rclpy
from repair_interfaces.msg import SystemStatus, ItemRequest, TaskState
from repair_interfaces.srv import TaskCancel, WorkDone, WorkRequest

mode, db, reps = sys.argv[1], sys.argv[2], int(sys.argv[3] if len(sys.argv) > 3 else 10)
rclpy.init(); node = rclpy.create_node('probe_l3b')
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
def done(tid): t = task(tid); return t is not None and t.state in (TaskState.SUCCESS, TaskState.FAILED, TaskState.CANCELED)
def robots_of(tid): t = task(tid); return list(t.robots) if t else []
def log(**kw): print('RESULT', json.dumps(kw, ensure_ascii=False), flush=True)

wait(lambda: len(seen['robots']) >= 2, 60); wait(lambda: False, 20)
# 1. 완주: driver → lift_1
t = time.monotonic(); a = request('driver', 'lift_1')
assigned = wait(lambda: robots_of(a.task_id), 60); first = robots_of(a.task_id)
wait(lambda: done(a.task_id) or getattr(task(a.task_id), 'state', None) == TaskState.ASSISTING, 600)
delivered = getattr(task(a.task_id), 'state', None) == TaskState.ASSISTING
if delivered: call(WorkDone, '/work/done', WorkDone.Request(task_id=a.task_id))
ok = wait(lambda: done(a.task_id), 600)
log(case='complete', mode=mode, accepted=a.accepted, message=a.message, robot=first, assign_s=round(time.monotonic() - t, 1),
    final=getattr(task(a.task_id), 'state', None), step=getattr(task(a.task_id), 'step', ''), delivered=delivered, finished=ok)
if mode == 'rmf_bid':
    # 2. 작업 중인 로봇은 배정되지 않음: 앞 배정 확정 뒤(after_assign) · 0.5 s 간격(gap_0.5s)
    def idle(): return all(not r.task_id for r in seen['robots'].values())
    for case in ('after_assign', 'gap_0.5s'):
        wait(idle, 300); wait(lambda: False, 3)
        a = request('driver', 'lift_1')
        if case == 'after_assign': wait(lambda: robots_of(a.task_id), 60)
        else: wait(lambda: False, 0.5)
        b = request('wrench', 'lift_2')
        wait(lambda: robots_of(a.task_id) and robots_of(b.task_id), 60)
        first, second = robots_of(a.task_id), robots_of(b.task_id)
        log(case=case, accepted=[a.accepted, b.accepted], first=first, second=second,
            different=bool(first) and bool(second) and first != second)
        for tid in (a.task_id, b.task_id):
            call(TaskCancel, '/work/cancel', TaskCancel.Request(task_id=tid))
        ended = wait(lambda: done(a.task_id) and done(b.task_id), 300)
        log(case=case + '_cancel', ended=ended, idle=wait(idle, 300))
    # 3. 경쟁 조건 반복: 배정 → 취소 → 복귀 (adapter REFUSED 수는 inside.sh 가 로그에서 센다)
    for i in range(reps):
        r = request('driver', 'lift_1'); got = wait(lambda: robots_of(r.task_id), 60)
        log(case='race', i=i, accepted=r.accepted, assigned=robots_of(r.task_id), step=getattr(task(r.task_id), 'step', ''))
        call(TaskCancel, '/work/cancel', TaskCancel.Request(task_id=r.task_id))
        ended = wait(lambda: done(r.task_id), 300)
        log(case='race_cancel', i=i, ended=ended, idle=wait(idle, 300))
        wait(lambda: False, 3)
con = sqlite3.connect(db)
log(case='db', mode=mode, tasks=con.execute('select task_id,state,robots,note from tasks').fetchall(),
    ledger=con.execute('select robot_id,request_type,destination,final_status,booking_id from rmf_requests').fetchall())
node.destroy_node(); rclpy.shutdown()
