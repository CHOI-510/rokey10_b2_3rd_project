import json, sqlite3, sys, time
import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_interfaces.msg import SystemStatus, ItemRequest
from repair_interfaces.srv import Summon, TaskCancel, WorkRequest

backend, db = sys.argv[1], sys.argv[2]
rclpy.init(); node = rclpy.create_node('probe')
seen = {'robots': {}, 'active': {}, 'tasks': []}
def status(m):
    seen['robots'] = {r.robot_id: r for r in m.robots}; seen['tasks'] = m.tasks
node.create_subscription(SystemStatus, '/control/status', status, 10)
qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
overlap = {'seen': False}
def act(rid, m):
    seen['active'][rid] = any(g.status in (1, 2, 3) for g in m.status_list)
    if seen['active'].get('robot1') and seen['active'].get('robot2'): overlap['seen'] = True
for rid in ('robot1', 'robot2'):
    node.create_subscription(GoalStatusArray, f'/{rid}/move_to/_action/status', lambda m, r=rid: act(r, m), qos)
def wait(pred, label, sec=150):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if pred(): return
    raise TimeoutError(f"{label}: { {k: (v.state, v.location) for k, v in seen['robots'].items()} }")
def call(kind, name, req):
    c = node.create_client(kind, name); assert c.wait_for_service(timeout_sec=30), name
    f = c.call_async(req); wait(f.done, name, 20); return f.result()
def pause(sec):
    end = time.monotonic() + sec
    wait(lambda: time.monotonic() >= end, 'pause', sec + 1)
def summon(rid, place):
    end = time.monotonic() + 40
    while True:
        a = call(Summon, '/robot/summon', Summon.Request(robot_id=rid, location=place))
        if a.accepted: return
        assert time.monotonic() < end, a.message
        pause(0.5)
def at(rid, place): return rid in seen['robots'] and seen['robots'][rid].location == place
def log(**kw): print('RESULT', json.dumps(kw, ensure_ascii=False), flush=True)

wait(lambda: len(seen['robots']) >= 2, 'status'); pause(20 if backend == 'rmf' else 3)
t = time.monotonic(); summon('robot1', 'lift_1_wait'); wait(lambda: at('robot1', 'lift_1_wait'), 'single')
log(case='summon', wall_s=round(time.monotonic() - t, 1))
overlap['seen'] = False
t = time.monotonic(); summon('robot1', 'stock_wait'); summon('robot2', 'waste_wait')
wait(lambda: at('robot1', 'stock_wait') and at('robot2', 'waste_wait'), 'concurrent', 240)
log(case='concurrent', wall_s=round(time.monotonic() - t, 1), both_move_to_active=overlap['seen'])
pause(2)
a = call(WorkRequest, '/work/request', WorkRequest.Request(items=[ItemRequest(item='part_A', count=1)], workplace='lift_2', robot_ids=['robot1']))
assert a.accepted, a.message
wait(lambda: seen['active'].get('robot1'), 'moving'); pause(2)
c = call(TaskCancel, '/work/cancel', TaskCancel.Request(task_id=a.task_id))
log(case='cancel_requested', accepted=c.accepted, message=c.message)
wait(lambda: at('robot1', 'charge_A') and not seen['active'].get('robot1'), 'return home', 240)
pause(3)
con = sqlite3.connect(db)
log(case='db', tasks=con.execute('select task_id,state from tasks').fetchall(),
    steps=[(s, round(d, 1), ok) for s, d, ok in con.execute('select step, ended_at-started_at, ok from task_steps order by id')],
    ledger=con.execute('select robot_id,destination,final_status,released_at is not null from rmf_requests').fetchall())
node.destroy_node(); rclpy.shutdown()
