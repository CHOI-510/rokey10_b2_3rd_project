"""L3-A Fake 2대 시나리오 (run_20261215_cpu_fake2/probe.py 를 고친 것). 인자: mode(on|off) DB경로."""
import json, sqlite3, sys, time
import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_interfaces.msg import SystemStatus
from repair_interfaces.srv import EquipmentCommand, Summon

mode, db = sys.argv[1], sys.argv[2]
rclpy.init(); node = rclpy.create_node('probe_l3a')
seen = {'robots': {}, 'active': {}, 'equip': {}}
def status(m):
    seen['robots'] = {r.robot_id: r for r in m.robots}; seen['equip'] = {e.equipment_id: e for e in m.equipment}
node.create_subscription(SystemStatus, '/control/status', status, 10)
qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def act(rid, m): seen['active'][rid] = any(g.status in (1, 2, 3) for g in m.status_list)
for rid in ('robot1', 'robot2'):
    node.create_subscription(GoalStatusArray, f'/{rid}/move_to/_action/status', lambda m, r=rid: act(r, m), qos)
def wait(pred, label, sec=150):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if pred(): return True
    print('TIMEOUT', label, {k: (v.state, v.location) for k, v in seen['robots'].items()}, flush=True)
    return False
def call(kind, name, req):
    c = node.create_client(kind, name); assert c.wait_for_service(timeout_sec=30), name
    f = c.call_async(req); wait(f.done, name, 20); return f.result()
def pause(sec):
    end = time.monotonic() + sec; wait(lambda: time.monotonic() >= end, 'pause', sec + 1)
def summon(rid, place):
    end = time.monotonic() + 40
    while True:
        a = call(Summon, '/robot/summon', Summon.Request(robot_id=rid, location=place))
        if a.accepted: return a
        if time.monotonic() > end: return a
        pause(0.5)
def equip(op, target):
    return call(EquipmentCommand, '/equipment/command', EquipmentCommand.Request(equipment_id='car_1', operation=op, target=target))
def at(rid, place): return rid in seen['robots'] and seen['robots'][rid].location == place
def car_idle(): e = seen['equip'].get('car_1'); return e is not None and e.state != 1
def log(**kw): print('RESULT', json.dumps(kw, ensure_ascii=False), flush=True)

wait(lambda: len(seen['robots']) >= 2 and 'car_1' in seen['equip'], 'status'); pause(20)

# 시나리오 1 (off 면 비교군): robot2 가 tool_rack_wait 로 RMF 이동 중 car_1 enter lift_1
t = time.monotonic(); summon('robot2', 'tool_rack_wait')
wait(lambda: seen['active'].get('robot2'), 'robot2 moving', 60); pause(1)
a = equip('enter', 'lift_1')
arrived = wait(lambda: at('robot2', 'tool_rack_wait') and not seen['active'].get('robot2'), 'robot2 arrive', 240)
wait(car_idle, 'car idle', 120)
e = seen['equip'].get('car_1')
log(case='s1_lock_while_other_robot_moves', mode=mode, lock_accepted=a.accepted, lock_message=a.message,
    robot2_arrived=arrived, robot2_wall_s=round(time.monotonic() - t, 1),
    car_state=getattr(e, 'state', None), car_position=getattr(e, 'position', ''), car_message=getattr(e, 'message', ''))

if mode == 'on' and a.accepted and getattr(e, 'position', '') == 'lift_1':
    # 시나리오 2: car_1 이 lift_1 에서 나가는 동안 robot1 → lift_1_park_1 (구역 안 장소) → 대기 후 도착
    pause(2); b = equip('exit', 'parking_1')
    wait(lambda: seen['equip'].get('car_1') and seen['equip']['car_1'].state == 1, 'car busy', 10)
    t = time.monotonic(); s = summon('robot1', 'lift_1_park_1')
    car_done = None
    while not (at('robot1', 'lift_1_park_1') and not seen['active'].get('robot1')):
        if not wait(lambda: True, 'tick', 1) or time.monotonic() - t > 300: break
        if car_done is None and car_idle(): car_done = round(time.monotonic() - t, 1)
    log(case='s2_robot_waits_for_zone', exit_accepted=b.accepted, exit_message=b.message, summon_accepted=s.accepted,
        car_done_s=car_done, robot1_arrive_s=round(time.monotonic() - t, 1), robot1_arrived=at('robot1', 'lift_1_park_1'))
else:
    log(case='s2_robot_waits_for_zone', status='NOT RUN', why='off 모드이거나 1번에서 차량이 lift_1 에 들어가지 않음')

pause(3)
con = sqlite3.connect(db)
log(case='db', mode=mode,
    steps=[(s, round(d or 0, 1), ok) for s, d, ok in con.execute('select step, ended_at-started_at, ok from task_steps order by id')],
    waits=con.execute('select * from waits').fetchall(),
    ledger=con.execute('select robot_id,destination,final_status,released_at is not null from rmf_requests').fetchall())
node.destroy_node(); rclpy.shutdown()
