"""L3-A 시나리오 3 (kit/probe.py 도움 함수 재사용). 인자: mode(s3a|s3b) DB경로."""
import json, os, sqlite3, sys, time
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

from geometry_msgs.msg import PoseWithCovarianceStamped
RECT, M = (1.0, 3.5, 4.8, 8.0), 1.5
def inside(p, m=0.0): return RECT[0]-m <= p[0] <= RECT[2]+m and RECT[1]-m <= p[1] <= RECT[3]+m
pose, track = {}, []
out = open(f'{os.path.dirname(os.path.abspath(__file__))}/{mode}-pose.csv', 'w'); out.write('wall_s,x,y,car_state,in_rect,in_rect_margin\n')
t0 = time.monotonic()
def on_pose(m):
    p = (m.pose.pose.position.x, m.pose.pose.position.y); pose['r1'] = p
    e = seen['equip'].get('car_1'); row = (round(time.monotonic()-t0, 2), round(p[0], 2), round(p[1], 2), getattr(e, 'state', None), int(inside(p)), int(inside(p, M)))
    track.append(row); out.write(','.join(map(str, row))+'\n'); out.flush()
node.create_subscription(PoseWithCovarianceStamped, '/robot1/amcl_pose', on_pose, 10)

wait(lambda: len(seen['robots']) >= 2 and 'car_1' in seen['equip'] and 'r1' in pose, 'status'); pause(20)
start = pose['r1']; t = time.monotonic(); s = summon('robot1', 'lift_1_wait')
if mode == 's3a':
    ok = wait(lambda: seen['active'].get('robot1') and inside(pose['r1'], M), 'enter margin', 150)
else:
    ok = wait(lambda: seen['active'].get('robot1') and abs(pose['r1'][0]-start[0]) + abs(pose['r1'][1]-start[1]) >= 1.0, 'start moving', 60)
at_req = pose['r1']; moving = bool(seen['active'].get('robot1')); n = len(track)
a = equip('enter', 'lift_1'); after = pose['r1']
arrived = wait(lambda: at('robot1', 'lift_1_wait') and not seen['active'].get('robot1'), 'robot1 arrive', 240)
arrive_s = round(time.monotonic()-t, 1)
car_state_at_arrival = getattr(seen['equip'].get('car_1'), 'state', None)
wait(car_idle, 'car idle', 150); e = seen['equip'].get('car_1')
log(case=mode, mode='on', summon_accepted=s.accepted, trigger_ok=ok, moving_at_request=moving,
    pose_at_request=[round(v, 2) for v in at_req], pose_after_response=[round(v, 2) for v in after],
    in_margin_at_request=inside(at_req, M), lock_accepted=a.accepted, lock_message=a.message,
    robot1_arrived=arrived, robot1_arrive_s=arrive_s, car_state_at_arrival=car_state_at_arrival,
    pose_samples_after_request=len(track)-n, rect_samples_after_request=sum(r[4] for r in track[n:]),
    max_y=max(r[2] for r in track), car_position=getattr(e, 'position', ''))
pause(3); node.destroy_node(); rclpy.shutdown()
