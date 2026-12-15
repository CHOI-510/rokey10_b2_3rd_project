"""python3 shot.py out.png  → 데모 상태로 관리자 GUI 를 오프스크린 렌더."""
import os, sys, time, types
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
sys.path.insert(0, os.path.dirname(__file__))
import stubs; stubs.install()
import numpy as np
from PyQt5 import QtWidgets, QtGui
from repair_interfaces.msg import RobotState as RS, TaskState as TS, BayState as BS, EquipmentState as ES
from repair_gui import worker_gui as g
N = types.SimpleNamespace
now = time.time()

def frame(w, h, hue):
    y, x = np.mgrid[0:h, 0:w]
    img = np.zeros((h, w, 3), np.uint8)
    img[..., 0] = (x * 255 // w); img[..., 1] = (y * 255 // h); img[..., 2] = hue
    return N(encoding='rgb8', width=w, height=h, step=w * 3, data=img.tobytes())

robots = [N(robot_id='robot1', state=RS.MOVING, battery=82, location='retail_shelf_search_start', task_id='T012', hardware='gripper', control='NAVIGATION', camera='nav_cam', role='carrier', session_id='S-lift_1', x=-14.5, y=2.0, yaw=1.57),
          N(robot_id='robot2', state=RS.PICKING, battery=64, location='tool_rack', task_id='T013', hardware='gripper', control='MANIPULATION', camera='wrist_cam', role='carrier', session_id='S-lift_2', x=-2.04, y=-7.84, yaw=-1.57),
          N(robot_id='robot3', state=RS.CHARGING, battery=37, location='charge_C', task_id='', hardware='suction', control='NAVIGATION', camera='', role='', session_id='', x=-15.5, y=-10.3, yaw=1.57)]
tasks = [N(task_id='T011', workplace='lift_1', items=[N(item='toolbox_A')], robots=['robot1'], state=TS.SUCCESS, step='완료'),
         N(task_id='T012', workplace='lift_1', items=[N(item='engine_oil')], robots=['robot1'], state=TS.WORKING, step='판매대 탐색 위치로 이동'),
         N(task_id='T013', workplace='lift_2', items=[N(item='toolbox_B')], robots=['robot2'], state=TS.WORKING, step='rack_pick · 공구상자 B 집기')]
ev = [N(stamp=now - 60 + i * 5, level=lv, robot_id=r, task_id=t, message=m, category=c) for i, (lv, r, t, c, m) in enumerate([
    ('info', '', 'T012', 'task', '작업 접수 · engine_oil → robot1'),
    ('info', 'robot1', 'T012', 'rmf', 'RMF 요청 발행 · retail_shelf_search_start'),
    ('info', 'robot1', 'T012', 'rmf', 'booking 확정 · 경유 t_west → t_central'),
    ('warn', 'robot2', 'T013', 'rmf', '교통 대기 · robot1 통과 후 진행'),
    ('info', 'robot2', 'T013', 'control', '제어권 NAVIGATION → MANIPULATION'),
    ('info', 'robot2', 'T013', 'camera', '손목 카메라 observe 시작'),
    ('warn', 'robot3', '', 'inventory', '배터리 37% · 자동 배정 기준(40%) 미만'),
    ('error', '', '', 'zone', 'lane closure ACK 시간 초과 · 차량 입고 보류'),
])]
inv = [N(item=i, location=l, count=c, min_count=m) for i, l, c, m in [('toolbox_A', 'tool_rack', 1, 1), ('toolbox_B', 'tool_rack', 2, 1), ('bulb_box', 'retail_shelf', 20, 3), ('engine_oil', 'retail_shelf', 19, 3), ('washer_fluid', 'retail_shelf', 20, 3), ('stock_box_s', 'stock', 20, 3), ('stock_box_l', 'stock', 2, 3), ('front_bumper', 'bumper_stock', 3, 1)]]
st = N(estop=False, robots=robots, tasks=tasks, locations=[N(name='retail_shelf', provisional=True), N(name='bumper_stock', provisional=True)],
       inventory=inv, events=ev,
       equipment=[N(equipment_id='lift_1', label='리프트 1', state=ES.IDLE, position='lowered', command='', phase='', message=''),
                  N(equipment_id='car_1', label='차량 1', state=ES.BUSY, position='parking_1', command='enter lift_2', phase='RUNNING', message='')],
       bays=[N(workplace='lift_1', state=BS.IN_SERVICE, vehicle_id='car_2', lift_position='raised', task_id='T012'),
             N(workplace='lift_2', state=BS.MOVING, vehicle_id='car_1', lift_position='lowered', task_id='')],
       sessions=[N(workplace='lift_1', state='ACTIVE', maintenance_done=False, robots=['robot1'], handoffs=['toolbox_A'])],
       queue=[N(task_id='T014', command='REQUEST', workplace='lift_2', reason='suction 로봇 배터리 부족')],
       capabilities=[N(name='feature.assist', enabled=False), N(name='feature.bumper_dispose', enabled=False), N(name='feature.cleanup', enabled=True)],
       zone_locks=['vehicle_entrance=car_1', 'lane_lift_2=car_1', 'vehicle_route_lift2=car_1'], evacuations=['robot1: lift_2_park_1 → refuge_east (T012)'],
       coop_pairs=[], tasks_done=11, tasks_success=10, tasks_failed=1, success_rate=0.91, avg_task_sec=212.0)

app = QtWidgets.QApplication(sys.argv)
sys.path.insert(0, str(stubs.REPO / 'repair_database'))
from repair_database.db import RepairDB
import random, tempfile
dbp = os.path.join(tempfile.mkdtemp(), 'demo.db'); db = RepairDB(dbp); random.seed(3)
db.load_inventory({'inventory': {i.item: {'location': i.location, 'count': i.count, 'min': i.min_count} for i in inv}})
steps = ['move stock', 'detect_pick engine_oil', 'move lift_1_tray', 'table_place', 'park', 'move tool_rack', 'rack_pick toolbox_A', 'cleanup_pick']
for k in range(1, 26):
    rid = random.choice(['robot1', 'robot2', 'robot3']); t0 = now - 4000 + k * 150
    t = N(id=f'T{k:03d}', workplace=random.choice(['lift_1', 'lift_2']), items=[random.choice(['toolbox_A', 'engine_oil', 'stock_box_s'])], robot_ids=[rid])
    db.task_created(t, k)
    for st_ in random.sample(steps, 4):
        d = random.uniform(5, 60); db.step(t.id, rid, st_, random.random() > 0.12, t0, t0 + d)
    db.task_finished(t, random.choices(['SUCCESS', 'FAILED', 'CANCELED'], [8, 1.5, 1])[0], '')
for e in ev: db.event(e.level, e.message, e.robot_id, e.task_id, e.category)
for k in range(9): db.equipment_done(random.choice(['lift_1', 'lift_2', 'car_1']), 'raise', '', random.choice(['SUCCESS'] * 4 + ['FAILED']), '', now - 50, now - 30)
for loc in ['lift_1_tray', 'tool_rack', 'stock', 'lift_1_tray']:
    wid = db.wait_started('T001', 'robot1', loc, 'robot2'); db._exec('UPDATE waits SET ended_at=? WHERE id=?', (time.time() + random.uniform(5, 40), wid))
node = g.GuiNode(); node.db_path = dbp
node.status = st
frames = {'/robot1/nav_cam/rgb': frame(640, 403, 60), '/robot2/wrist_cam/rgb': frame(640, 403, 200)}
for attr in ('cam_frames',):
    if hasattr(node, attr):
        getattr(node, attr).update(frames)
if hasattr(node, 'cam_frame'):
    node.cam_frame = frames['/robot1/nav_cam/rgb']
w = g.MainWindow(node); w.resize(1600, 960); w.show()
for _ in range(3):
    w.refresh(); app.processEvents()
if hasattr(node, 'cam_frames'):
    node.cam_frames.update(frames); w.refresh(); app.processEvents()
w.grab().save(sys.argv[1])
print('saved', sys.argv[1])
for i, name in ((0, 'tab_map'), (2, 'tab_bay'), (4, 'tab_ops')):
    w.status_tabs.setCurrentIndex(i); w.refresh(); app.processEvents()
    w.grab().save(sys.argv[1].replace('.png', f'_{name}.png'))
ctl = w.control_tabs
for i, name in ((1, 'ctl_ops'), (3, 'ctl_equip')):
    ctl.setCurrentIndex(i); w.refresh(); app.processEvents()
    w.grab().save(sys.argv[1].replace('.png', f'_{name}.png'))
mw = w.shop_map; mw.mouseDoubleClickEvent(None); mw.update_status(st); app.processEvents()
mw.big.grab().save(sys.argv[1].replace('.png', '_bigmap.png'))
w.show_page(1); app.processEvents(); w.db_page.reload(); app.processEvents()
w.grab().save(sys.argv[1].replace('.png', '_db.png'))
