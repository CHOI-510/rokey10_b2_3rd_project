"""L3-A 리프트별 차량 경로 구역 시나리오 (kit/probe.py 도움 함수 재사용). 인자: mode(s1|s2|s3c|s4) DB경로."""
import json, math, os, sqlite3, sys, time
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
def equip(car, op, target):
    return call(EquipmentCommand, '/equipment/command', EquipmentCommand.Request(equipment_id=car, operation=op, target=target))
def at(rid, place): return rid in seen['robots'] and seen['robots'][rid].location == place
def log(**kw): print('RESULT', json.dumps(kw, ensure_ascii=False), flush=True)

from geometry_msgs.msg import PoseWithCovarianceStamped
RECTS = {'vehicle_route_lift1': (-3.8, -4.3, 0.0, 0.0), 'vehicle_route_lift2': (8.0, -0.5, 11.0, 0.5),
         'lane_lift_1': (1.0, 3.5, 4.8, 8.0), 'lane_lift_2': (11.5, 3.8, 14.9, 8.0)}
CAR, LIFT, RID, DEST = {'s1': ('car_2', 'lift_2', 'robot2', 'tool_rack_wait'), 's2': ('car_2', 'lift_2', 'robot1', 'lift_2_wait'),
                        's3c': ('car_2', 'lift_2', 'robot1', 'waste_wait'), 's4': ('car_1', 'lift_1', 'robot2', 'tool_rack_wait')}[mode]
ZONES = [f'vehicle_route_{LIFT.replace("_", "")}', f'lane_{LIFT}']
def dist(p, r): return math.hypot(max(r[0]-p[0], 0, p[0]-r[2]), max(r[1]-p[1], 0, p[1]-r[3]))
def car(): return seen['equip'].get(CAR)
def busy(): return car() is not None and car().state == 1
pose, track = {}, []
out = open(f'{os.path.dirname(os.path.abspath(__file__))}/{mode}-pose.csv', 'w'); out.write('wall_s,robot,x,y,car_state\n')
t0 = time.monotonic()
def on_pose(rid, m):
    p = (m.pose.pose.position.x, m.pose.pose.position.y); pose[rid] = p
    s = getattr(car(), 'state', None); now = round(time.monotonic()-t0, 2)
    if rid == RID: track.append((now, p, s))
    out.write(f'{now},{rid},{p[0]:.2f},{p[1]:.2f},{s}\n'); out.flush()
for rid in ('robot1', 'robot2'):
    node.create_subscription(PoseWithCovarianceStamped, f'/{rid}/amcl_pose', lambda m, r=rid: on_pose(r, m), 10)

wait(lambda: len(seen['robots']) >= 2 and CAR in seen['equip'] and len(pose) == 2, 'status'); pause(20)
start = pose[RID]; t = time.monotonic()
def enter():
    a = equip(CAR, 'enter', LIFT); wait(busy, 'car busy', 10); return a
if mode == 's3c':
    s = summon(RID, DEST); wait(lambda: math.dist(pose[RID], start) >= 1.0, 'start moving', 90)
    at_req = pose[RID]; a = enter(); t_lock = time.monotonic()
else:
    at_req = pose[RID]; a = enter(); t_lock = time.monotonic(); s = summon(RID, DEST)
n = len(track); car_done = None; arrive = None; moved_before_done = 0.0
while time.monotonic() - t_lock < 450 and (arrive is None or car_done is None):
    rclpy.spin_once(node, timeout_sec=0.05)
    if car_done is None and a.accepted and car() is not None and car().state != 1: car_done = round(time.monotonic()-t_lock, 1)
    if car_done is None: moved_before_done = max(moved_before_done, math.dist(pose[RID], at_req))
    if arrive is None and at(RID, DEST) and not seen['active'].get(RID): arrive = round(time.monotonic()-t_lock, 1)
during = [p for _, p, st in track[n:] if st == 1]
log(case=mode, robot=RID, destination=DEST, car=CAR, lift=LIFT, lock_accepted=a.accepted, lock_message=a.message, summon_accepted=s.accepted,
    pose_at_request=[round(v, 2) for v in at_req], dist_to_zones_at_request={z: round(dist(at_req, RECTS[z]), 2) for z in ZONES},
    car_done_s=car_done, robot_arrive_s=arrive, moved_before_car_done_m=round(moved_before_done, 2),
    samples_while_car_busy=len(during), min_dist_while_busy_m={z: (round(min(dist(p, RECTS[z]) for p in during), 2) if during else None) for z in ZONES},
    in_zone_samples_while_busy={z: sum(dist(p, RECTS[z]) == 0 for p in during) for z in ZONES},
    last_pose_while_busy=[round(v, 2) for v in during[-1]] if during else None, car_position=getattr(car(), 'position', ''))
pause(3)
con = sqlite3.connect(db)
log(case='db', mode=mode, waits=con.execute('select * from waits').fetchall(),
    ledger=con.execute('select robot_id,destination,final_status,released_at is not null from rmf_requests').fetchall())
node.destroy_node(); rclpy.shutdown()
