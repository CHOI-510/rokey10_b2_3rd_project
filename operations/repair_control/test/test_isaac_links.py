"""Isaac 쪽 문자열 링크 (팔 · 장비) — ROS · Isaac 없이 정지 처리만 (PR #17 리뷰 3차)."""
import os
import sys
import types

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))


class Pub:
    def __init__(self):
        self.out = []

    def publish(self, m):
        self.out.append(m.data)


@pytest.fixture
def fake_ros(monkeypatch):
    node = types.SimpleNamespace(pub=Pub(), cb=None)
    node.create_publisher = lambda *a: node.pub
    node.create_subscription = lambda t, name, cb, q: setattr(node, 'cb', cb)
    node.destroy_node = lambda: None
    rclpy = types.ModuleType('rclpy')
    rclpy.ok, rclpy.init = (lambda: True), (lambda: None)
    rclpy.create_node = lambda n: node
    rclpy.spin_once = lambda *a, **k: None
    msg = types.ModuleType('std_msgs.msg')

    class String:
        def __init__(self, data=''):
            self.data = data
    msg.String = String
    monkeypatch.setitem(sys.modules, 'rclpy', rclpy)
    monkeypatch.setitem(sys.modules, 'std_msgs', types.ModuleType('std_msgs'))
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', msg)
    monkeypatch.syspath_prepend(os.path.join(REPO, 'isaacpjt', 'repair_shop'))
    for m in ('equipment_link',):
        sys.modules.pop(m, None)
    node.send = lambda text: node.cb(String(text))
    return node


def test_equipment_stop_while_queued_never_starts(fake_ros):
    import equipment_link as E
    started = []

    class Motion:
        def __init__(self, cfg):
            pass

        def start(self, op, target, sim_time):
            started.append(op)
            return 'running'

        def step(self, sim_time):
            return 'running'

        def stop(self, sim_time):
            pass
    E.MOTIONS['lift'] = Motion
    r = E.EquipmentRunner('lift_1', {'kind': 'lift'})
    fake_ros.send('s-1 raise')
    fake_ros.send('s-1 stop')                            # 시작 전에 정지
    r.step(1.0)
    assert started == [] and fake_ros.pub.out[-1] == 's-1 fail stopped'


def test_equipment_stop_while_running(fake_ros):
    import equipment_link as E
    stopped = []

    class Motion:
        def __init__(self, cfg):
            pass

        def start(self, op, target, sim_time):
            return 'running'

        def step(self, sim_time):
            return 'running'

        def stop(self, sim_time):
            stopped.append(True)
            return 'fail:stopped'
    E.MOTIONS['lift'] = Motion
    r = E.EquipmentRunner('lift_1', {'kind': 'lift'})
    fake_ros.send('s-2 raise')
    r.step(1.0)
    fake_ros.send('s-2 stop')
    r.step(1.0)
    assert stopped and fake_ros.pub.out[-1] == 's-2 fail stopped'


class FakeLiftJoint:
    lower = 0.0
    upper = 0.45

    def __init__(self):
        self.q = 0.0
        self.targets = []

    def position(self):
        if self.q is None:
            raise RuntimeError('PhysX pose unavailable')
        return self.q

    def set_target(self, target):
        self.targets.append(target)


@pytest.fixture
def lift_motion(fake_ros, monkeypatch):
    import equipment_link as E

    joint = FakeLiftJoint()
    clock = types.SimpleNamespace(now=0.0)
    motion = E.LiftMotion({'joint': '/joint', 'carriage': '/carriage'})
    monkeypatch.setattr(E, 'time', types.SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(motion, '_bind_joint', lambda: joint)
    return motion, joint, clock


def test_lift_requires_live_position_and_settling(lift_motion):
    motion, joint, _ = lift_motion
    joint.q = None
    assert motion.start('raise', '', 0.0) == 'fail:physics_unavailable'
    assert joint.targets == []

    joint.q = 0.0
    assert motion.start('raise', '', 0.0) == 'running'
    joint.q = 0.30
    assert motion.step(1.0) == 'running'
    assert joint.targets[-1] == pytest.approx(0.18)
    joint.q = 0.445
    assert motion.step(2.6) == 'running'
    assert joint.targets[-1] == 0.45
    assert motion.step(2.7) == 'running'
    assert motion.step(2.8) == 'running'
    assert motion.step(2.91) == 'done'


def test_lift_watchdog_with_no_physics_steps(lift_motion):
    motion, _, clock = lift_motion
    assert motion.start('lower', '', 2.0) == 'running'
    assert motion.step(2.0) == 'running'
    assert motion.step(None) == 'running'
    clock.now = motion.TIMEOUT
    assert motion.step(None) == 'fail:timeout'


def test_lift_stop_uses_actual_position_and_accepts_next_command(lift_motion):
    motion, joint, _ = lift_motion
    assert motion.start('raise', '', 0.0) == 'running'
    joint.q = 0.21
    assert motion.stop(1.0) == 'running'
    assert joint.targets == [0.0, 0.21]
    assert motion.step(1.05) == 'running'
    assert motion.step(1.3) == 'fail:stopped'
    assert motion.start('lower', '', 1.35) == 'running'
    assert motion.step(2.6) == 'running'
    assert joint.targets[-1] == 0.0


def test_equipment_duplicate_command_ids_are_ignored(fake_ros):
    import equipment_link as E

    link = E.EquipmentLink('lift_1')
    fake_ros.send('dup-1 raise')
    fake_ros.send('dup-1 raise')
    assert link.take() == ('dup-1', 'raise', '')
    assert link.take() is None


def test_non_spawning_scene_uses_only_valid_preplaced_robots(monkeypatch, capsys):
    monkeypatch.syspath_prepend(os.path.join(REPO, 'isaacpjt', 'repair_shop'))
    from spawn import active_robot_configs

    placed = {'name': 'robot1', 'prim': '/World/r1', 'tcp_prim': '/World/r1/tcp'}
    clone = {'name': 'robot3', 'clone_from': 'robot1'}
    preplaced_clone = {'name': 'robot2', 'clone_from': 'robot1', 'prim': '/World/r2',
                      'tcp_prim': '/World/r2/tcp', 'graph': '/World/r2_graph'}
    invalid = {'name': 'robot4', 'prim': '/World/r4', 'tcp_prim': '/World/r4/tcp'}
    valid = {path for r in [placed, preplaced_clone] for key, path in r.items()
             if key in ('prim', 'tcp_prim', 'graph')}
    stage = types.SimpleNamespace(GetPrimAtPath=lambda p: types.SimpleNamespace(
        IsActive=lambda: True) if p in valid else None)
    assert active_robot_configs({'robots': [placed, clone, preplaced_clone, invalid]}, stage) == [
        placed, preplaced_clone]
    messages = capsys.readouterr().out
    assert 'robot3' in messages and 'warning' in messages
    assert 'robot4' in messages and "prim='/World/r4'" in messages


def test_home_failure_never_replies_success(fake_ros):
    import arm_link as A

    ok, failed = ('a-1', True, ''), ('a-1', False, 'grasp_lost')
    stopped = ('a-1', False, 'stopped')
    assert A.home_result(ok, 'done') == ok
    assert A.home_result(stopped, 'done') == stopped
    for r in ('fail', 'running'):                    # running = 시간 초과
        assert A.home_result(ok, r) == ('a-1', False, 'home_failed')
        assert A.home_result(failed, r) == ('a-1', False, 'home_failed')
        assert A.home_result(stopped, r) == ('a-1', False, 'stop_home_failed')
        assert A.home_result(None, r) is None        # 시작 · 관측 뒤 접기는 응답 없음


def test_home_timer_uses_sim_time_with_wall_cap(fake_ros):
    import arm_link as A

    t = A.HomeTimer(sim_now=100.0, wall_now=1000.0)
    assert t.remaining(119.0, 1060.0) > 0          # 느린 GPU: wall 60 s 가 지나도 sim 19 s 면 계속
    assert t.remaining(120.0, 1060.0) <= 0         # sim 20 s
    assert t.remaining(101.0, 1090.0) <= 0         # sim 이 거의 안 가면 wall 90 s
    t = A.HomeTimer(sim_now=100.0, wall_now=1000.0)
    assert t.remaining(0.5, 1001.0) == 20.0        # Stop → Play 로 sim 시간이 되감김


@pytest.fixture
def wrist(fake_ros, monkeypatch):
    import numpy as np

    monkeypatch.syspath_prepend(os.path.join(REPO, 'isaacpjt'))
    import wrist_cam_bridge as camera
    from bridges import manipulator_bridge as bridge
    from bridges.observation import Observation, PROFILES

    clock = types.SimpleNamespace(now=10.0)
    monkeypatch.setattr(camera, 'time', types.SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(bridge, 'time', types.SimpleNamespace(monotonic=lambda: clock.now))
    w = object.__new__(camera.WristCamBridge)
    w.scan_id, w.observe_until, w.scan_until = None, 0.0, 0.0
    w.prepare_capture = lambda: True
    w.publish_tf = lambda t: None
    captures, moves = [], []
    w.publish_capture = lambda t, **_: captures.append(t)
    arm = object.__new__(bridge.SkillExecutor)
    vars(arm).update(task=None, pending=None, coop_locked=False, homing=False, attach=False,
                     observation=Observation(), held={}, toolbox_camera=w, world=types.SimpleNamespace(current_time=1.0),
                     toolbox_load_uncertain=False, toolbox_slots={}, toolbox_batch=None, cfg={'items': {}},
                     link=types.SimpleNamespace(take=lambda: None, spin=lambda: None, stop_requested=lambda _: False),
                     local_cancel=False, rcfg={'name': 'robot1'}, homes=[])
    arm._start_home = lambda: arm.homes.append(True)
    arm.motion = types.SimpleNamespace(
        arm=None, _ready=lambda: True,
        _positions=lambda _: np.deg2rad(PROFILES['workbench_top']['target_deg']),
        goto_joints=lambda q: moves.append(q) or 'running',
        home=lambda: 'running')
    return w, arm, moves, captures, clock, camera


def test_wrist_camera_never_moves_arm_without_detect_request(wrist):
    w, arm, moves, captures, _, _ = wrist
    arm.step()
    assert moves == [] and captures == [] and arm.homes == []


def test_wrist_camera_observes_only_during_request_then_folds(wrist):
    w, arm, moves, captures, clock, camera = wrist
    w._on_observe(types.SimpleNamespace(data=True))
    arm.step()
    assert len(moves) == 1 and not captures
    clock.now += camera.OBSERVE_TTL
    arm.step()
    assert len(moves) == 2
    arm.motion.goto_joints = lambda q: 'done'
    arm.step()
    arm.step()
    assert arm.homes == [True] and not captures


def test_wrist_camera_waits_until_pose_settles(wrist):
    w, arm, moves, captures, _, _ = wrist
    w._on_observe(types.SimpleNamespace(data=True))
    arm.motion.goto_joints = lambda q: 'done'
    arm.step()
    assert not captures
    arm.world.current_time += 0.11
    arm.step()
    assert captures == [arm.world.current_time]


@pytest.mark.parametrize('busy', ['active_task', 'cooperative'])
def test_wrist_camera_yields_to_arm_work(wrist, busy):
    w, arm, moves, captures, _, _ = wrist
    w._on_observe(types.SimpleNamespace(data=True))
    if busy == 'active_task':
        arm.task = types.SimpleNamespace(cid='working', done=False, step=lambda _: None)
    else:
        arm.coop_locked = True
    arm.step()
    assert not moves and not captures


def test_arm_step_timeout_uses_sim_time_with_wall_cap(fake_ros, monkeypatch):
    import arm_link as A

    clock = types.SimpleNamespace(now=1000.0)
    monkeypatch.setattr(A, 'time', types.SimpleNamespace(monotonic=lambda: clock.now))

    def task(results):
        t = object.__new__(A.ArmTask)
        t.done, t.ok, t.reason, t.i, t.timer = False, False, '', 0, None
        t.attach, t.held, t.m, t.arm = False, {}, None, {'step_timeout': 35.0}
        t.steps = [('a', lambda: results.pop(0) if results else 'running'), ('b', lambda: 'running')]
        return t

    def at(t, sim, wall):
        clock.now = wall
        t.step(sim)
        return t.done

    t = task([])
    assert not at(t, 100.0, 1000.0)
    assert not at(t, 134.0, 1080.0)                # 느린 GPU: wall 80 s 여도 sim 34 s 면 계속
    assert at(t, 135.0, 1081.0) and t.reason == 'timeout_a'
    t = task([])
    assert not at(t, 100.0, 1000.0)
    assert at(t, 101.0, 1090.0)                    # sim 이 거의 안 가면 wall 90 s
    t = task(['running', 'done'])                  # 다음 단계는 다시 셈
    assert not at(t, 100.0, 1000.0)
    assert not at(t, 130.0, 1060.0)
    assert not at(t, 140.0, 1070.0)
    assert not at(t, 170.0, 1140.0)
    assert at(t, 175.0, 1141.0) and t.reason == 'timeout_b'


def test_suction_pick_place_dispatch_uses_calibrated_executor(fake_ros, monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock

    monkeypatch.syspath_prepend(os.path.join(REPO, 'isaacpjt'))
    from bridges.skill_registry import create_task
    task_factory = Mock()
    monkeypatch.setitem(sys.modules, 'arm_skills.suction_transfer', SimpleNamespace(SuctionTransfer=task_factory))
    executor = SimpleNamespace(rcfg={'name': 'robot3', 'hardware': 'suction'}, held={}, motion=Mock(), cfg={},
                               local_only=False)
    create_task(executor, 'request-1', 'pick', 'stock_box_l', 'fresh-pose')
    task_factory.assert_called_once_with('request-1', 'pick', 'stock_box_l', executor.motion, executor.rcfg,
                                        executor.cfg, executor.held, executor=executor, cv_pose='fresh-pose')


def test_vehicle_terminal_dock_ramps_to_zero_and_holds_heading(fake_ros, monkeypatch):
    import math
    from types import SimpleNamespace
    import equipment_link as E

    motion = E.VehicleMotion({
        'prim': '/World/VehicleRuntime/car_1',
        'asset': 'car',
        'route_root': '/World/VehicleRoutes',
        'lifts': {},
        'wheelbase_m': 2.84,
        'max_speed_mps': 2.0,
        'deceleration_mps2': 0.85,
        'acceleration_mps2': 0.65,
        'max_steer_rad': 0.54,
        'lookahead_m': 1.4,
        'terminal_lookahead_min_m': 0.3,
        'terminal_approach_distance_m': 4.0,
        'terminal_approach_speed_mps': 0.5,
        'stop_tolerance_m': 0.08,
        'settle_time_s': 0.3,
    })
    motion.operation = 'enter'
    motion.phases = []
    motion._smooth_points([(-1.90, -0.50), (-1.90, 3.54)], -1, -math.pi / 2)
    motion._activate_phase()
    motion.prim = True
    motion.target = 'lift_1'
    motion.deadline = float('inf')
    motion.last_sim_time = 10.0
    motion.speed = 0.077
    motion.body = SimpleNamespace(
        GetVelocityAttr=lambda: SimpleNamespace(Get=lambda: (0.0, 0.0, 0.0)),
        GetAngularVelocityAttr=lambda: SimpleNamespace(Get=lambda: (0.0, 0.0, 0.0)),
    )
    writes = []
    pose = [(-1.873, 3.537), -math.pi / 2 + 0.02]
    monkeypatch.setattr(motion, '_pose', lambda: (pose[0], pose[1]))
    monkeypatch.setattr(motion, '_write_velocity', lambda s, w: writes.append((s, w)))
    monkeypatch.setattr(motion, '_enable_pad_contact', lambda: None)
    monkeypatch.setattr(motion, '_release_route', lambda: None)
    clock = types.SimpleNamespace(now=0.0)
    monkeypatch.setattr(E, 'time', types.SimpleNamespace(monotonic=lambda: clock.now))

    # dt = 0.05s: speed ramps down from 0.077 to 0.0 without spinning sideways, settles 0.3s -> done
    results = []
    for step_idx in range(1, 15):
        res = motion.step(10.0 + step_idx * 0.05)
        results.append(res)
        if res == 'done':
            break

    assert results[-1] == 'done'
    assert motion.speed == 0.0
    assert writes[-1] == (0.0, 0.0)
    # Every active steering command must keep yaw rate bounded toward phase_yaw (no pure-pursuit spike)
    assert all(abs(w) <= 0.05 for _, w in writes)
    # Near terminal lookahead with larger speed and lateral offset, align heading rather than turning into lateral offset
    motion.phase_index = 0
    motion.stable_since = None
    motion.speed = 0.25
    pose[0] = (-1.87, 3.39)   # remaining = 0.15 m <= terminal_lookahead_min (0.3)
    pose[1] = -math.pi / 2 + 0.05
    writes.clear()
    assert motion.step(11.0) == 'running'
    assert writes[-1][1] < 0.0   # corrects positive +0.05 rad yaw error smoothly back toward -pi/2
