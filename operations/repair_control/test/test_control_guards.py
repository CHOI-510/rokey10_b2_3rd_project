"""시연 전 관제 보호: 범퍼 접수 경로 하나 · 작업 중 로봇 복귀 거절 · 잠글 구역 밖 피난점 · 협동 미종료 복구."""
import sqlite3
import subprocess
import sys
import types

import pytest
from fakes import FakeNode, wait_until
from repair_interfaces.msg import RobotState, TaskState

from repair_common import names
from repair_control.reservations import Reservations
from repair_database.db import RepairDB

WP = 'lift_1'
BUMPER_ZONES = ['bumper_route_west', 'bumper_route_road', 'bumper_route_rack']


class Client:
    def server_is_ready(self):
        return True


def make(profile='real'):
    n = FakeNode(db=RepairDB(':memory:'), profile=profile)
    n.reservations = Reservations(n.locs['zones'])
    for r in n.robots.values():
        n.reservations.try_acquire(r.home, r.id)
    n.cooperative_client = Client()
    return n


# ── 1. 범퍼 접수 경로
@pytest.fixture
def started(monkeypatch):
    calls = []

    class Runner:
        def __init__(self, node, task, pair, pickup, receiving, task_type='?', reserve=False):
            calls.append((pickup, receiving, task_type, reserve, [r.id for r in pair]))

        def start(self):
            pass
    # 실행기 모듈은 rclpy · action_msgs 가 필요해 통째로 대신한다
    monkeypatch.setitem(sys.modules, 'repair_control.cooperative_transport', types.SimpleNamespace(CooperativeRunner=Runner))
    return calls


def test_work_request_and_ops_start_the_same_bumper_job(started):
    a, b = make(), make()
    before = a.inventory.items[names.FRONT_BUMPER]['count']
    assert a.ops.bumper_request(WP, [])[0]
    assert b.ops.command('REQUEST', WP, [names.FRONT_BUMPER])[0]
    assert started[0] == started[1]
    pickup, _, kind, reserve, _ = started[0]
    assert (pickup, kind, reserve) == ('coop_stage_leader', 'BUMPER_SUPPLY', True)   # 예전 CLI 경로는 stock · 구역 없음
    assert a.inventory.items[names.FRONT_BUMPER]['count'] == before - 1


def test_bumper_request_keeps_leader_follower_order(started):
    n = make()
    assert n.ops.bumper_request(WP, ['robot2', 'robot1'])[0]
    assert started[0][-1] == ['robot2', 'robot1']


@pytest.mark.parametrize('ids, word', [(['robot1', 'robot1'], '두 대'), (['robot1', 'robot3'], 'gripper'),
                                       (['robot9'], '가동 중이 아닌'), (['robot1', 'robot2', 'robot3'], '두 대만')])
def test_bad_bumper_request_changes_nothing(started, ids, word):
    n = make()
    before = n.inventory.items[names.FRONT_BUMPER]['count']
    ok, tid, _, msg = n.ops.bumper_request(WP, ids)
    assert not ok and not tid and word in msg
    assert not started and not n.tasks.tasks and not n.ops.queue
    assert n.inventory.items[names.FRONT_BUMPER]['count'] == before


def test_bumper_request_rejected_when_pair_busy_or_estop(started):
    n = make()
    n.robots['robot1'].task_id = 'T9'
    assert not n.ops.bumper_request(WP, [])[0]
    n.robots['robot1'].task_id = ''
    n.estop = True
    assert n.ops.bumper_request(WP, [])[2] == 'ESTOP'
    assert not started


# ── 2. 복귀 명령
def working_robot(n, state):
    r = n.robots['robot1']
    t = n.tasks.create(['driver'], WP, [r])
    t.state = state
    r.task_id, r.state = t.id, RobotState.WAITING
    return r, t


@pytest.mark.parametrize('state', [TaskState.WORKING, TaskState.ASSISTING])
def test_return_home_refuses_robot_waiting_inside_a_task(state):
    n = make()
    r, t = working_robot(n, state)
    ok, _, code, msg = n.ops.command('RETURN_HOME', WP, robot_ids=['robot1'])
    assert not ok and code == 'REJECTED' and t.id in msg
    assert r.state == RobotState.WAITING and r.log == []              # 주행 명령이 나가지 않음


def test_return_home_moves_idle_robot_and_names_the_excluded_one():
    n = make()
    r, t = working_robot(n, TaskState.WORKING)
    idle = n.robots['robot2']
    idle.state = RobotState.WAITING
    ok, _, _, msg = n.ops.command('RETURN_HOME', WP, robot_ids=['robot1', 'robot2'])
    assert ok and 'robot2 복귀' in msg and t.id in msg
    assert wait_until(lambda: idle.state == RobotState.CHARGING) and r.log == []


def test_return_home_refuses_robot_being_evacuated():
    n = make()
    r = n.robots['robot1']
    r.state, r.yield_req = RobotState.WAITING, True
    assert not n.ops.command('RETURN_HOME', WP, robot_ids=['robot1'])[0] and r.log == []


# ── 3. 피난점
def test_refuge_inside_locked_rect_is_never_chosen():
    n = make('fake')
    r = n.robots['robot3']
    at = lambda loc: (n.locs['locations'][loc]['x'], n.locs['locations'][loc]['y'])
    drive = r.move_to

    def move_to(loc):                                                 # 실제 로봇처럼 도착하면 좌표도 바뀐다
        ok = drive(loc)
        r.x, r.y = at(r.location)
        return ok
    r.move_to, r.location, r.state = move_to, 'stock_wait', RobotState.WAITING
    r.x, r.y = at('stock_wait')
    n.reservations.release_all(r.id)
    n.reservations.try_acquire('stock_wait', r.id)
    pair = [n.robots['robot1'], n.robots['robot2']]

    def lock():
        return n.reservations.acquire_transport('T1', 'coop_stage_leader', 'lift_1_tray', pair,
                                                n.robots.values(), BUMPER_ZONES)
    assert not lock()                                                 # 서쪽 통로 안에 있어 아직 못 잠근다
    ok, why = n.evac.clear(BUMPER_ZONES, 'T1')
    assert ok, why
    assert r.location == 'refuge_east'                                # 더 가까운 refuge_west 는 잠글 rect 안
    assert lock()


def test_refuge_outside_the_zones_is_still_the_nearest():
    n = make('fake')
    r = n.robots['robot3']
    r.location = 'stock_wait'
    assert n.evac._refuge_for(r, ['lane_lift_2']) == 'refuge_west'


# ── 4. 협동 미종료 복구
def stuck_db(tmp_path, kind='BUMPER_SUPPLY'):
    path = str(tmp_path / 'repair.db')
    n = FakeNode(db=RepairDB(path))
    task = n.tasks.create([names.FRONT_BUMPER], WP, [n.robots['robot1'], n.robots['robot2']])
    n.inventory.take_all([names.FRONT_BUMPER], persist=lambda c: n.db.task_created(task, task.seq, stock=c))
    n.db.task_meta(task.id, kind, '', None)
    other = n.tasks.create(['driver'], 'lift_2', [n.robots['robot3']])
    n.db.task_created(other, other.seq)
    n.db.close()
    return path, task.id, other.id


def rows(path, sql):
    c = sqlite3.connect(path)
    try:
        return c.execute(sql).fetchall()
    finally:
        c.close()


def test_recover_shows_only_until_confirmed(tmp_path, capsys):
    from repair_control.coop_recover import main
    path, tid, _ = stuck_db(tmp_path)
    assert main(['--db', path]) == 1 and tid in capsys.readouterr().out
    assert main(['--db', path, '--confirm']) == 2                     # 확인한 사람 없음
    db = RepairDB(path)
    assert db.unfinished_for_item(names.FRONT_BUMPER) == [tid]
    db.close()


@pytest.mark.parametrize('kind, flag, delta', [('BUMPER_SUPPLY', [], 0), ('BUMPER_SUPPLY', ['--bumper-at-rack'], 1),
                                               ('BUMPER_DISPOSE', ['--bumper-at-rack'], 0)])
def test_recover_closes_only_bumper_and_keeps_history(tmp_path, kind, flag, delta):
    from repair_control.coop_recover import main
    path, tid, other = stuck_db(tmp_path, kind)
    stock = "SELECT count FROM inventory WHERE item='front_bumper'"
    before = rows(path, stock)[0][0]
    assert main(['--db', path, '--confirm', '--by', '은정', *flag]) == 0
    state, note = rows(path, f"SELECT state, note FROM tasks WHERE task_id='{tid}'")[0]
    assert state == 'CANCELED' and '은정' in note
    assert rows(path, stock)[0][0] == before + delta
    assert rows(path, f"SELECT finished_at FROM tasks WHERE task_id='{other}'") == [(None,)]
    assert main(['--db', path, '--confirm', '--by', '은정', *flag]) == 0  # 두 번 실행해도 재고가 또 늘지 않음
    assert rows(path, stock)[0][0] == before + delta


def test_recover_refuses_while_another_process_has_the_db_open(tmp_path, capsys):
    from repair_control.coop_recover import main
    path, tid, _ = stuck_db(tmp_path)
    p = subprocess.Popen([sys.executable, '-c',
                          'import sys; f=open(sys.argv[1]); print("ok", flush=True); sys.stdin.read()', path],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        p.stdout.readline()
        assert main(['--db', path, '--confirm', '--by', '은정']) == 2
        assert str(p.pid) in capsys.readouterr().out
    finally:
        p.communicate()
    assert rows(path, f"SELECT finished_at FROM tasks WHERE task_id='{tid}'") == [(None,)]


def _vehicle_evacuation_case(robot_xy):
    from test_equipment import BAYS, FakeClient, idle
    from repair_common.config_loader import load_equipment
    from repair_control.equipment import EquipmentManager

    n = make('fake')
    n.evac.hold_still_sec = 0.2
    r = n.robots['robot1']
    if robot_xy is not None:
        r.x, r.y, r.yaw = *robot_xy, 0.0
    origin = r.location
    entered = __import__('threading').Event()
    car = FakeClient(hold=True)

    def slow_move(loc):
        if loc == 'toolbox_scan':
            entered.set()
            r._cancel.clear()
            for _ in range(200):
                if r._cancel.is_set():
                    r.state = RobotState.WAITING
                    return False
                __import__('time').sleep(0.01)
            return False
        r.location = loc
        r.state = RobotState.WAITING
        return True

    r.move_to = slow_move
    n.mover.name = 'reservations'
    m = EquipmentManager(n, load_equipment(), lambda eid: car if eid == 'car_2' else FakeClient(), BAYS)
    m.items['car_2'].position = 'parking_2'

    class FakeInterlock:
        def route(self, eid, lift, op):
            return 'P', [[(7.5, -4.0), (14.5, -4.0), (14.5, 4.0), (7.5, 4.0)]]

        def route_current(self, eid, payload):
            return True

        def pose_in_regions(self, x, y, yaw, regions):
            return 7.5 <= x <= 14.5 and -4.0 <= y <= 4.0

        def occupied_robots(self, regions):
            return [], []

        def occupancy(self, regions):
            return ''

    m.interlock = FakeInterlock()

    # Simulate an active task mid-motion inside Reservations.try_start_move
    import threading
    r.task_id = 'T99'
    move_res = {}
    t = threading.Thread(target=lambda: move_res.__setitem__('ok', n.mover.go(r, 'toolbox_scan')), daemon=True)
    t.start()
    assert entered.wait(2.0)
    assert 'robot1' in n.reservations.local_moves

    ok, msg = m.command('car_2', 'enter', 'lift_2')
    assert ok, msg
    t.join(3.0)
    assert wait_until(lambda: bool(car.calls), timeout=4.0)
    location_during_entry = r.location
    assert r.state == RobotState.YIELDING
    assert not n.reservations.unconfirmed_moves
    assert 'vehicle_route_lift2' in n.reservations.zone_snapshot()

    car.release()
    assert wait_until(idle(m, 'car_2'), timeout=4.0)
    assert m.items['car_2'].position == 'lift_2'
    assert n.reservations.zone_snapshot() == {}
    assert wait_until(lambda: r.yield_req is False, timeout=2.0)
    return origin, location_during_entry


def test_vehicle_enter_holds_moving_robot_outside_the_path_in_place_then_resumes_task():
    origin, location_during_entry = _vehicle_evacuation_case((-8.5, -8.4))   # far from car_2's swept path
    assert location_during_entry == origin


def test_vehicle_enter_relocates_moving_robot_whose_pose_is_unknown():
    _, location_during_entry = _vehicle_evacuation_case(None)           # no pose: cannot prove it is clear
    assert location_during_entry in ('refuge_west', 'refuge_east')


def test_vehicle_enter_relocates_moving_robot_inside_the_path_then_resumes_task():
    _, location_during_entry = _vehicle_evacuation_case((10.0, 0.0))    # inside car_2's swept path
    assert location_during_entry in ('refuge_west', 'refuge_east')
