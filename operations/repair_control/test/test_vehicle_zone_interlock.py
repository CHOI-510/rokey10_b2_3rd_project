"""Stage 4 unit tests: vehicle path interlock staging/preempt + Layer 1 bottleneck corridors."""
import threading
import time
from types import SimpleNamespace

from fakes import FakeRobot, _Log, wait_until
from test_equipment import FakeTasks
from repair_interfaces.msg import EquipmentState, RobotState

from repair_common.config_loader import load_equipment, load_locations, load_robots, location_xyyaw
from repair_control.equipment import EquipmentManager
from repair_control.reservations import Reservations, go
from repair_control.vehicle_interlock import (
    _sweep, point_in_regions, polyline_intersects_regions, rect_polygon, stage_before_regions,
)


LOCS = load_locations()
ROBOTS_CFG = load_robots()['robots']


class _TestRobot(FakeRobot):
    def __init__(self, node, rid, start_loc, move_time=0.02):
        super().__init__(node, rid, ROBOTS_CFG[rid], move_time=move_time)
        self.location = start_loc
        self.x, self.y, self.yaw = location_xyyaw(LOCS, start_loc)
        self.vehicle_preempted = False

    def move_to(self, loc):
        return self.move_to_pose(loc, location_xyyaw(LOCS, loc))

    def move_to_pose(self, loc, pose):
        if self.control_override in ('MANIPULATION', 'QUARANTINED'):
            return False
        self.state = RobotState.MOVING
        self._cancel.clear()
        tx, ty, tyaw = pose
        sx, sy = self.x, self.y
        steps = max(2, int(self.move_time / 0.005))
        for i in range(1, steps + 1):
            if self._cancel.is_set() or self.node.estop:
                return False
            time.sleep(self.move_time / steps)
            frac = i / steps
            self.x = sx + (tx - sx) * frac
            self.y = sy + (ty - sy) * frac
        if self._cancel.is_set() or self.node.estop:
            return False
        self.x, self.y, self.yaw = tx, ty, tyaw
        self.log.append(('move', loc, (round(tx, 2), round(ty, 2))))
        if not loc.endswith(':vehicle_wait'):
            self.location = loc
        return True


class FakeCarClient:
    def __init__(self, hold=True):
        self.gate = threading.Event()
        if not hold:
            self.gate.set()
        self.calls = []
        self.cancelled = False

    def ready(self):
        return True

    def cancel(self):
        self.cancelled = True
        self.gate.set()

    def release(self):
        self.gate.set()

    def send(self, op, target, on_phase):
        self.calls.append((op, target))
        on_phase('RUNNING')
        self.gate.wait(5.0)
        return not self.cancelled, 'ok' if not self.cancelled else 'CANCELED'


class _TestNode:
    def __init__(self, rids=('robot1', 'robot2')):
        self.estop = False
        self.events = _Log()
        self.tasks = FakeTasks()
        self.locs = LOCS
        self.capabilities = SimpleNamespace(profile='fake')
        self.reservations = Reservations(LOCS.get('zones'), LOCS.get('corridors'))
        self.robots = {}
        homes = {'robot1': 'charge_A', 'robot2': 'charge_B', 'robot3': 'charge_C'}
        for rid in rids:
            r = _TestRobot(self, rid, homes[rid])
            self.robots[rid] = r
            self.reservations.try_acquire(r.location, rid)


def _legacy_cfg():
    cfg = load_equipment()
    cfg['vehicle_path_interlock'] = {'enabled': False}
    return cfg


def test_unrelated_robot_route_not_globally_blocked_by_active_vehicle():
    node = _TestNode(('robot1',))
    car = FakeCarClient(hold=True)
    mgr = EquipmentManager(
        node, _legacy_cfg(), lambda eid: car if eid == 'car_1' else FakeCarClient(hold=False),
        {wp: c['lift'] for wp, c in LOCS['workplaces'].items()},
    )
    mgr.items['car_1'].position = 'parking_1'
    assert mgr.command('car_1', 'enter', 'lift_2')[0]
    assert wait_until(lambda: bool(car.calls))
    # robot1 moves charge_A -> stock (west corridor x <= -6.5, disjoint from lift_2 x >= 7.6)
    assert go(node, node.robots['robot1'], 'stock')
    assert node.robots['robot1'].location == 'stock'
    car.release()
    assert wait_until(lambda: mgr.items['car_1'].state == EquipmentState.IDLE)


def test_intersecting_path_stages_outside_active_vehicle_zone_and_resumes():
    node = _TestNode(('robot1',))
    r1 = node.robots['robot1']
    r1.location = 'stock'
    r1.x, r1.y, r1.yaw = location_xyyaw(LOCS, 'stock')
    node.reservations.release_all('robot1')
    node.reservations.try_acquire('stock', 'robot1')

    car = FakeCarClient(hold=True)
    mgr = EquipmentManager(
        node, _legacy_cfg(), lambda eid: car if eid == 'car_1' else FakeCarClient(hold=False),
        {wp: c['lift'] for wp, c in LOCS['workplaces'].items()},
    )
    mgr.items['car_1'].position = 'parking_1'
    assert mgr.command('car_1', 'enter', 'lift_2')[0]
    assert wait_until(lambda: bool(car.calls))

    done = {}

    def drive():
        done['ok'] = go(node, r1, 'lift_2_tray')

    th = threading.Thread(target=drive, daemon=True)
    th.start()
    # Wait until robot1 stages at vehicle boundary in WAITING state
    assert wait_until(lambda: any(m[1] == 'lift_2_tray:vehicle_wait' for m in r1.log) and r1.state == RobotState.WAITING)
    # Robot must stay strictly outside all locked lift_2 vehicle rects
    locked_rects = [rect_polygon(LOCS['zones'][z]['rect'])
                    for z in ('vehicle_route_lift2', 'vehicle_arc_lift2', 'lane_lift_2')]
    assert not point_in_regions(r1.x, r1.y, locked_rects, node.reservations.robot_radius('robot1'))
    assert not done  # Still waiting for vehicle to clear

    car.release()
    th.join(5.0)
    assert done.get('ok') is True
    assert r1.location == 'lift_2_tray'


def test_moving_robot_outside_zone_preempted_when_vehicle_called_then_resumes():
    node = _TestNode(('robot1',))
    r1 = node.robots['robot1']
    r1.location = 'stock'
    r1.x, r1.y, r1.yaw = location_xyyaw(LOCS, 'stock')
    r1.move_time = 0.40
    node.reservations.release_all('robot1')
    node.reservations.try_acquire('stock', 'robot1')

    car = FakeCarClient(hold=True)
    mgr = EquipmentManager(
        node, _legacy_cfg(), lambda eid: car if eid == 'car_1' else FakeCarClient(hold=False),
        {wp: c['lift'] for wp, c in LOCS['workplaces'].items()},
    )
    mgr.items['car_1'].position = 'parking_1'

    done = {}
    th = threading.Thread(target=lambda: done.update(ok=go(node, r1, 'lift_2_tray')), daemon=True)
    th.start()
    assert wait_until(lambda: 'robot1' in node.reservations.local_moves)
    # Robot1 is outside lift_2 zone while approaching lift_2_tray
    ok, msg = mgr.command('car_1', 'enter', 'lift_2')
    assert ok, msg
    assert wait_until(lambda: bool(car.calls) and r1.state == RobotState.WAITING)
    assert 'ok' not in done

    r1.move_time = 0.02
    car.release()
    th.join(5.0)
    assert done.get('ok') is True
    assert r1.location == 'lift_2_tray'


def test_robot_inside_vehicle_zone_fails_closed():
    node = _TestNode(('robot1',))
    r1 = node.robots['robot1']
    r1.x, r1.y = 2.0, 2.5  # inside vehicle_arc_lift1
    car = FakeCarClient(hold=False)
    mgr = EquipmentManager(
        node, _legacy_cfg(), lambda eid: car if eid == 'car_1' else FakeCarClient(hold=False),
        {wp: c['lift'] for wp, c in LOCS['workplaces'].items()},
    )
    mgr.items['car_1'].position = 'parking_1'
    ok, _ = mgr.command('car_1', 'enter', 'lift_1')
    assert not ok
    assert not car.calls


def test_stage_geometry_and_corridor_serialization():
    sweep = _sweep([(18.0, -2.5), (12.6, -2.5), (12.6, 1.5)], 4.5, 1.9, 1.0, 0.75)
    pts = [(-7.14, -1.54), (12.69, 0.05), (12.59, 1.53)]
    assert polyline_intersects_regions(pts, sweep, 0.67)
    staged = stage_before_regions(pts, sweep, 0.67)
    assert staged is not None
    assert not point_in_regions(staged[0], staged[1], sweep, 0.67)

    # Layer 1 corridor token: same charger bay (charge_A <-> charge_A_wait) serializes,
    # while distinct charger bays (charge_A vs charge_B) proceed concurrently for multi-robot crossing.
    res = Reservations(LOCS.get('zones'), LOCS.get('corridors'))
    assert res.try_start_move('tool_rack', 'robot1', origin_loc='charge_A',
                              path_xy=[(-8.5, -8.4), (4.8, -5.6)])
    assert not res.try_start_move('charge_A_wait', 'robot2', origin_loc='stock',
                                  path_xy=[(-7.14, -1.54), (-8.5, -6.8)])
    assert res.try_start_move('stock', 'robot3', origin_loc='charge_B',
                              path_xy=[(-6.0, -8.4), (-7.14, -1.54)])
    res.finish_move('robot1', True)
    res.finish_move('robot3', True)
    assert res.try_start_move('charge_A_wait', 'robot2', origin_loc='stock',
                              path_xy=[(-7.14, -1.54), (-8.5, -6.8)])


def test_encounter_abort_triggers_staggered_backoff_and_succeeds_on_retry(monkeypatch):
    from repair_control import reservations as res_mod

    monkeypatch.setattr(res_mod, '_encounter_backoff_s', lambda robot, attempt: 0.05)
    node = _TestNode(('robot3',))
    r3 = node.robots['robot3']
    attempts = {'n': 0}
    orig_move_to = r3.move_to

    def flaky_encounter_move(loc):
        attempts['n'] += 1
        if attempts['n'] == 1:
            r3.last_message = 'No safe encounter maneuver'
            return False
        r3.last_message = ''
        return orig_move_to(loc)

    r3.move_to = flaky_encounter_move
    assert go(node, r3, 'stock') is True
    assert attempts['n'] == 2
    assert r3.location == 'stock'
    assert 'robot3' not in node.reservations.unconfirmed_moves
