"""장비 수동 조작 — 명령 검사 · 안전 규칙 · 상태 기억 · 정지 · 비상정지 (ROS 없이)."""
import threading
import time
from types import SimpleNamespace

from fakes import _Log, wait_until
from repair_interfaces.msg import BayState, EquipmentState

from repair_common.config_loader import load_equipment, load_locations
from repair_control.equipment import EquipmentManager


class FakeClient:
    """장비 액션 서버 흉내. hold=True 면 release() 전까지 실행 중으로 남는다."""

    def __init__(self, ok=True, hold=False, online=True):
        self.ok, self.online = ok, online
        self.gate = threading.Event()
        if not hold:
            self.gate.set()
        self.calls = []
        self.cancelled = False

    def ready(self):
        return self.online

    def cancel(self):
        self.cancelled = True
        self.gate.set()

    def release(self):
        self.gate.set()

    def send(self, op, target, on_phase):
        self.calls.append((op, target))
        on_phase('RUNNING')
        self.gate.wait(5)
        if self.cancelled:
            return False, 'CANCELED'
        return self.ok, 'ok' if self.ok else 'fail'


class Task:
    def __init__(self, tid, wp, done=False):
        self.id, self.workplace, self.done = tid, wp, done

    def finished(self):
        return self.done


class FakeTasks:
    """TaskManager.active_in 과 같은 모양."""

    def __init__(self):
        self.tasks = {}

    def active_in(self, workplace):
        return next((t.id for t in self.tasks.values() if t.workplace == workplace and not t.finished()), '')


class Node:
    def __init__(self):
        self.estop = False
        self.events = _Log()
        self.tasks = FakeTasks()
        self.capabilities = SimpleNamespace(profile='fake')


BAYS = {wp: c['lift'] for wp, c in load_locations()['workplaces'].items()}


def legacy_equipment_config():
    """Exercise the named-zone backend independently of live Isaac telemetry."""
    config = load_equipment()
    config['vehicle_path_interlock'] = {'enabled': False}
    return config


def make(**clients):
    node = Node()
    made = {}

    def factory(eid):
        made[eid] = clients.get(eid) or FakeClient()
        return made[eid]
    return EquipmentManager(node, load_equipment(), factory, BAYS), made, node



def test_isaac_vehicle_command_fails_closed_without_live_route():
    from repair_control.reservations import Reservations

    node = Node()
    node.capabilities.profile = 'real'
    node.cb = None
    node.create_subscription = lambda *args, **kwargs: None
    node.create_timer = lambda *args, **kwargs: None
    node.mover = SimpleNamespace(name='reservations')
    node.reservations = Reservations(load_locations()['zones'])
    client = FakeClient()
    manager = EquipmentManager(node, load_equipment(), lambda _: client, BAYS)

    accepted, reason = manager.command('car_1', 'enter', 'lift_1')

    assert not accepted and '실시간 차량 경로 정보 없음' in reason
    assert not client.calls and not node.reservations.zone_snapshot()


def place(m, **where):
    """차량 위치 바로 지정 (테스트 준비용)."""
    for vid, pos in where.items():
        m.items[vid].position = pos


def idle(m, eid):
    return lambda: m.items[eid].state == EquipmentState.IDLE


def test_config_has_lifts_and_cars():
    m, _, _ = make()
    assert {'lift_1', 'lift_2', 'car_1', 'car_2'} == set(m.items)
    assert [s.equipment_id for s in m.to_msgs()] == list(m.items)
    assert m.parking == ['parking_1', 'parking_2']


def test_lift_raise_lower_updates_position():
    m, c, _ = make()
    place(m, car_1='parking_1', car_2='parking_2')
    ok, _ = m.command('lift_1', 'raise')
    assert ok and wait_until(idle(m, 'lift_1'))
    assert m.items['lift_1'].position == 'raised' and c['lift_1'].calls == [('raise', '')]
    assert m.command('lift_1', 'lower')[0] and wait_until(idle(m, 'lift_1'))
    assert m.items['lift_1'].position == 'lowered'
    assert m.items['lift_2'].position == 'lowered'                       # 리프트 2 는 따로


def test_bad_names_and_targets_are_rejected():
    m, _, _ = make()
    assert not m.command('lift_3', 'raise')[0]
    assert not m.command('lift_1', 'fly')[0]
    assert not m.command('car_1', 'enter', '')[0]
    assert not m.command('car_1', 'exit', 'lift_2')[0]                    # 출고 target 은 주차 자리


def test_cars_start_where_config_says():
    m, _, _ = make()
    cfg = load_equipment()['equipment']
    for vid in ('car_1', 'car_2'):
        assert m.items[vid].position == cfg[vid]['start']


def test_enter_and_exit_rules():
    m, _, _ = make()
    place(m, car_1='parking_1', car_2='parking_2')
    assert m.command('lift_1', 'raise')[0] and wait_until(idle(m, 'lift_1'))
    ok, msg = m.command('car_1', 'enter', 'lift_1')
    assert not ok and '내려가 있지 않음' in msg                            # 올라간 리프트로는 입고 불가
    assert m.command('lift_1', 'lower')[0] and wait_until(idle(m, 'lift_1'))
    assert m.command('car_1', 'enter', 'lift_1')[0] and wait_until(idle(m, 'car_1'))
    assert m.items['car_1'].position == 'lift_1'
    ok, msg = m.command('car_2', 'enter', 'lift_1')
    assert not ok and '이미' in msg                                        # 한 구역에 한 대
    assert not m.command('car_1', 'enter', 'lift_2')[0]                   # 이미 리프트에 있음
    ok, msg = m.command('car_1', 'exit', 'parking_2')
    assert not ok and 'car_2' not in msg and '이미' in msg                 # 주차 자리 차 있음
    assert m.command('car_1', 'exit', 'parking_1')[0] and wait_until(idle(m, 'car_1'))
    assert m.items['car_1'].position == 'parking_1'
    assert not m.command('car_1', 'exit', 'parking_1')[0]                 # 리프트에 없음


def test_lift_cannot_move_while_car_drives_in_or_out():
    car = FakeClient(hold=True)
    m, _, _ = make(car_1=car)
    place(m, car_1='parking_1', car_2='parking_2')
    assert m.command('car_1', 'enter', 'lift_1')[0]
    assert wait_until(lambda: car.calls)
    ok, msg = m.command('lift_1', 'raise')
    assert not ok and '드나드는 중' in msg
    assert m.command('lift_2', 'raise')[0]                                # 다른 리프트는 됨
    car.release()
    assert wait_until(idle(m, 'car_1'))
    car.gate.clear()
    assert m.command('car_1', 'exit', 'parking_1')[0]                     # 나가는 중에도
    assert wait_until(lambda: len(car.calls) == 2)
    assert not m.command('lift_1', 'raise')[0]
    car.release()


def test_no_exit_while_task_in_service():
    m, _, node = make()
    place(m, car_1='lift_1', car_2='parking_2')
    node.tasks.tasks['T001'] = Task('T001', 'lift_1')
    ok, msg = m.command('car_1', 'exit', 'parking_1')
    assert not ok and 'T001' in msg
    node.tasks.tasks['T001'].done = True
    assert m.command('car_1', 'exit', 'parking_1')[0]


def test_bay_states():
    car = FakeClient(hold=True)
    m, _, node = make(car_2=car)
    place(m, car_1='lift_1', car_2='parking_1')
    bays = {b.workplace: b for b in m.bay_msgs()}
    assert bays['lift_1'].state == BayState.PARKED and bays['lift_1'].vehicle_id == 'car_1'
    assert bays['lift_2'].state == BayState.EMPTY and bays['lift_2'].lift_position == 'lowered'
    assert m.bay_vehicle('lift_1') == 'car_1' and m.bay_vehicle('lift_2') == ''
    node.tasks.tasks['T002'] = Task('T002', 'lift_1')
    assert {b.workplace: b for b in m.bay_msgs()}['lift_1'].state == BayState.IN_SERVICE
    assert m.command('car_2', 'enter', 'lift_2')[0]
    assert wait_until(lambda: car.calls)
    b2 = {b.workplace: b for b in m.bay_msgs()}['lift_2']
    assert b2.state == BayState.MOVING and b2.vehicle_id == 'car_2'
    assert m.bay_vehicle('lift_2') == ''                                  # 들어오는 중엔 아직 없음
    car.release()
    assert wait_until(idle(m, 'car_2'))
    assert m.bay_vehicle('lift_2') == 'car_2'


def test_one_command_at_a_time_and_stop():
    lift = FakeClient(hold=True)
    m, _, _ = make(lift_1=lift)
    assert m.command('lift_1', 'raise')[0]
    assert not m.command('lift_1', 'lower')[0]                            # 실행 중
    assert m.command('lift_1', 'stop')[0] and lift.cancelled
    assert wait_until(lambda: m.items['lift_1'].state == EquipmentState.FAILED)
    assert m.items['lift_1'].position == 'unknown'                        # 중간에 멈춤 → 확인 필요
    place(m, car_1='parking_1')
    assert not m.command('car_1', 'enter', 'lift_1')[0]                   # 확인 전엔 입고 불가


def test_estop_cancels_and_blocks():
    lift = FakeClient(hold=True)
    m, _, node = make(lift_1=lift)
    assert m.command('lift_1', 'raise')[0]
    node.estop = True
    m.estop()
    assert lift.cancelled
    assert not m.command('lift_2', 'raise')[0]


def test_offline_server():
    m, _, _ = make(lift_2=FakeClient(online=False))
    ok, msg = m.command('lift_2', 'raise')
    assert not ok and '서버 없음' in msg
    assert m.items['lift_2'].to_msg().state == EquipmentState.OFFLINE


def test_results_go_to_db(tmp_path):
    from repair_database.db import RepairDB
    m, _, node = make(lift_2=FakeClient(ok=False))
    node.db = RepairDB(str(tmp_path / 'r.db'))
    assert m.command('lift_1', 'raise')[0] and wait_until(idle(m, 'lift_1'))
    assert m.command('lift_2', 'raise')[0]
    assert wait_until(lambda: m.items['lift_2'].state == EquipmentState.FAILED)
    rows = node.db._all('SELECT equipment_id, operation, result FROM equipment_log ORDER BY id')
    assert rows == [{'equipment_id': 'lift_1', 'operation': 'raise', 'result': 'SUCCESS'},
                    {'equipment_id': 'lift_2', 'operation': 'raise', 'result': 'FAILED'}]
    node.db.close()


def test_cancel_before_goal_accepted_is_not_lost(monkeypatch):
    """PR #17 리뷰: goal 수락 전 stop · 비상정지가 사라지면 raise 가 그대로 성공했다."""
    import sys
    import types

    class Fut:
        def __init__(self, value=None, delay=0.0):
            self.value, self.at = value, time.monotonic() + delay

        def done(self):
            return time.monotonic() >= self.at

        def result(self):
            return self.value

    class GoalHandle:
        accepted = True

        def __init__(self):
            self.cancelled = False

        def cancel_goal_async(self):
            self.cancelled = True

        def get_result_async(self):
            ok = not self.cancelled
            res = types.SimpleNamespace(result=types.SimpleNamespace(success=ok, message='ok' if ok else 'stopped'))
            return Fut(res, 0.05)

    class SlowActionClient:
        def __init__(self, *a, **k):
            self.gh = GoalHandle()

        def send_goal_async(self, goal, feedback_callback=None):
            return Fut(self.gh, 0.3)                     # 수락이 늦게 옴

        def server_is_ready(self):
            return True

    monkeypatch.setitem(sys.modules, 'rclpy.action', types.SimpleNamespace(ActionClient=SlowActionClient))
    real = sys.modules.get('repair_interfaces.action')
    eq_action = types.SimpleNamespace(EquipmentTask=types.SimpleNamespace(Goal=lambda: types.SimpleNamespace()),
                                      MoveTo=getattr(real, 'MoveTo', object), PickPlace=getattr(real, 'PickPlace', object),
                                      ManipTask=getattr(real, 'ManipTask', object))
    monkeypatch.setitem(sys.modules, 'repair_interfaces.action', eq_action)
    from repair_control.equipment import EquipmentClient

    c = EquipmentClient(node=None, eid='lift_1', cb=None)
    out = {}
    c.begin()                                            # 관제가 명령을 접수(BUSY)하는 순간
    th = threading.Thread(target=lambda: out.update(r=c.send('raise', '', lambda p: None)))
    th.start()
    time.sleep(0.05)
    c.cancel()                                           # 수락 전 정지
    th.join(3)
    assert c.client.gh.cancelled and out['r'] == (False, 'stopped')
    assert c._cancel_pending is False and c._goal is None   # 다음 명령에 남지 않음
    c.cancel()                                           # 명령이 끝난 뒤 온 정지는 무시돼야 함
    c.client.gh = GoalHandle()
    c.begin()
    assert c.send('lower', '', lambda p: None) == (True, 'ok')   # 새 명령은 취소 안 된 채 정상



def test_estop_pressed_while_checking_ready_blocks_command():
    """PR #17 리뷰 2차: 준비 확인(ready) 도중 비상정지 → 이미 estop 검사를 통과한 명령이 진행되면 안 됨."""
    m, made, node = make()

    def ready_then_estop():
        node.estop = True                                # 확인하는 사이 비상정지
        return True
    made['lift_1'].ready = ready_then_estop
    ok, msg = m.command('lift_1', 'raise')
    assert not ok and '비상정지' in msg
    assert made['lift_1'].calls == [] and m.items['lift_1'].state != EquipmentState.BUSY


def _client_with(monkeypatch, action_client_cls, **kw):
    import sys
    import types
    monkeypatch.setitem(sys.modules, 'rclpy.action', types.SimpleNamespace(ActionClient=action_client_cls))
    real = sys.modules.get('repair_interfaces.action')
    monkeypatch.setitem(sys.modules, 'repair_interfaces.action', types.SimpleNamespace(
        EquipmentTask=types.SimpleNamespace(Goal=lambda: types.SimpleNamespace()),
        MoveTo=getattr(real, 'MoveTo', object), PickPlace=getattr(real, 'PickPlace', object),
                                      ManipTask=getattr(real, 'ManipTask', object)))
    from repair_control.equipment import EquipmentClient
    return EquipmentClient(node=None, eid='lift_1', cb=None, **kw)


def test_goal_accepted_after_timeout_is_cancelled(monkeypatch):
    """PR #17 리뷰 2차: 수락 응답이 accept_timeout 을 넘겨 오면 그 goal 도 취소돼야 하고, 'stopped' 로 꾸미지 않는다."""
    class Late:
        def __init__(self):
            self.gh = type('GH', (), {'accepted': True, 'cancelled': False,
                                      'cancel_goal_async': lambda s: setattr(s, 'cancelled', True)})()
            self.cbs = []
            self.done_flag = False

        def done(self):
            return self.done_flag

        def result(self):
            return self.gh

        def add_done_callback(self, cb):
            self.cbs.append(cb)
            if self.done_flag:
                cb(self)

        def arrive(self):                                # 뒤늦게 수락 도착
            self.done_flag = True
            for cb in self.cbs:
                cb(self)

    late = Late()

    class AC:
        def __init__(self, *a, **k):
            pass

        def send_goal_async(self, goal, feedback_callback=None):
            return late

        def server_is_ready(self):
            return True

    c = _client_with(monkeypatch, AC, accept_timeout=0.2)
    c.begin()
    ok, msg = c.send('raise', '', lambda p: None)
    assert ok is False and msg != 'stopped' and '수락 응답 없음' in msg   # 정지 확인 전엔 stopped 아님
    assert not late.gh.cancelled
    late.arrive()
    assert late.gh.cancelled                             # 늦게 온 goal 도 바로 취소


def test_stop_during_command_accept_is_not_lost(monkeypatch):
    """리뷰 4차: BUSY 표시 직후 · 취소 받을 준비(begin) 전에 들어온 stop 이 유실되던 틈."""
    class Slow:
        def __init__(self, *a, **k):
            self.gh = None

        def send_goal_async(self, goal, feedback_callback=None):
            class GH:
                accepted, cancelled = True, False

                def cancel_goal_async(s):
                    s.cancelled = True

                def get_result_async(s):
                    class F:
                        def done(f):
                            return True

                        def result(f):
                            import types as t
                            return t.SimpleNamespace(result=t.SimpleNamespace(
                                success=not s.cancelled, message='ok' if not s.cancelled else 'stopped'))
                    return F()
            self.gh = GH()
            at = time.monotonic() + 0.3                  # 수락이 늦게 옴 → stop 이 반드시 명령 진행 중에 도착

            class F:
                def done(f):
                    return time.monotonic() >= at

                def result(f):
                    return self.gh
            return F()

        def server_is_ready(self):
            return True
    c = _client_with(monkeypatch, Slow)
    node = Node()
    m = EquipmentManager(node, load_equipment(), lambda eid: c if eid == 'lift_1' else FakeClient(), BAYS)
    holder = {}
    th = threading.Thread(target=lambda: holder.update(r=m.command('lift_1', 'raise')))
    th.start()
    assert wait_until(lambda: c.client.gh is not None)  # 전송 후 수락 전
    assert m.command('lift_1', 'stop')[0]
    th.join(2)
    assert wait_until(lambda: m.items['lift_1'].state != EquipmentState.BUSY)
    assert c.client.gh.cancelled and m.items['lift_1'].state == EquipmentState.FAILED
