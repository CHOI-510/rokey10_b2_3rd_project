"""CPU checks for the paired Isaac and ROS bringup entry points."""
import importlib.util
from itertools import combinations
from math import dist
from pathlib import Path
import subprocess
import sys

import pytest
import yaml
from launch import LaunchContext
from launch.actions import OpaqueFunction

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / 'isaacpjt/repair_shop'
sys.path.insert(0, str(SIM))
from spawn import load_config, select_robots  # noqa: E402


def load_launch(name, monkeypatch):
    path = ROOT / f'repair_bringup/launch/{name}.launch.py'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda package: str(ROOT / package))
    monkeypatch.setenv('REPAIR_CONFIG_DIR', str(ROOT / 'repair_common/config'))
    return module


@pytest.mark.parametrize('count', [1, 2, 4])
def test_paired_robot_selection(count, monkeypatch):
    names = [f'robot{i}' for i in range(1, count + 1)]
    selection = ','.join(names)
    cfg = load_config()
    select_robots(cfg, selection)
    assert [robot['name'] for robot in cfg['robots']] == names
    module = load_launch('pc_a', monkeypatch)
    actions = module.generate_launch_description().entities
    context = LaunchContext()
    context.launch_configurations.update(robots=selection, encounter_yield='false')
    setup = next(action for action in actions if isinstance(action, OpaqueFunction))
    includes = setup.execute(context)
    assert [dict(include.launch_arguments)['ns'] for include in includes] == names
    for include in includes:
        args = dict(include.launch_arguments)
        assert {'sensor_odom', 'wheel_kinematics_file', 'fake_manip', 'use_sim_time'} <= args.keys()


@pytest.mark.parametrize('selection', ['robot1,robot1', 'robot99'])
def test_both_entry_points_reject_invalid_ids(selection, monkeypatch):
    with pytest.raises(ValueError):
        select_robots(load_config(), selection)
    module = load_launch('pc_a', monkeypatch)
    context = LaunchContext()
    context.launch_configurations['robots'] = selection
    setup = next(action for action in module.generate_launch_description().entities
                 if isinstance(action, OpaqueFunction))
    with pytest.raises(RuntimeError):
        setup.execute(context)


def test_spawn_centers_match_amcl_homes():
    robots = yaml.safe_load((ROOT / 'repair_common/config/robots.yaml').read_text())['robots']
    locations = yaml.safe_load((ROOT / 'repair_common/config/locations.yaml').read_text())['locations']
    spawns = load_config()['robots']
    for entry in spawns:
        home = locations[robots[entry['name']]['home']]
        assert entry['spawn'] == [home[key] for key in ('x', 'y', 'yaw')]
    assert min(dist(a['spawn'][:2], b['spawn'][:2]) for a, b in combinations(spawns, 2)) == pytest.approx(2.6)


def test_missing_sensor_integration_fails_before_isaac_import():
    entry = SIM / 'run_sim.py'
    isolated = (
        'import runpy, sys; '
        'sys.modules["sensor_input"] = None; '
        'sys.path.insert(0, sys.argv[1]); '
        'del sys.argv[0:2]; runpy.run_path(sys.argv[0], run_name="__main__")'
    )
    result = subprocess.run([sys.executable, '-c', isolated, str(SIM), str(entry), '--sensor-odom'],
                            capture_output=True, text=True, check=False)
    assert result.returncode == 2
    assert 'unavailable until the Isaac sensor input module is integrated' in result.stderr


def test_four_robots_cannot_enable_two_robot_yield(monkeypatch):
    module = load_launch('pc_a', monkeypatch)
    context = LaunchContext()
    context.launch_configurations.update(robots='', encounter_yield='true',
                                         encounter_safety_verified='true', fake_nav='', use_fake='false')
    setup = next(action for action in module.generate_launch_description().entities
                 if isinstance(action, OpaqueFunction))
    with pytest.raises(RuntimeError, match='2대'):
        setup.execute(context)


def test_ground_truth_amcl_params_are_isolated(monkeypatch):
    module = load_launch('robot', monkeypatch)
    params = ROOT / 'repair_navigation/params/nav2_params.yaml'
    first = Path(module._params_for('robot3', params))
    second = Path(module._params_for('robot3', params))
    try:
        assert first != second
        pose = yaml.safe_load(first.read_text())['amcl']['ros__parameters']['initial_pose']
        assert pose == {'x': -15.5, 'y': -10.3, 'z': 0.0, 'yaw': 1.570796}
    finally:
        first.unlink()
        second.unlink()


def test_sensor_launch_rejects_unverified_wheels(monkeypatch):
    module = load_launch('robot', monkeypatch)
    context = LaunchContext()
    context.launch_configurations.update(
        ns='robot4', use_fake='false', fake_nav='', sensor_odom='true', require_sim_mode='true',
        wheel_kinematics_file=str(ROOT / 'repair_navigation/params/wheel_kinematics.yaml'))
    with pytest.raises(RuntimeError, match='verified wheel_names'):
        module._setup(context)


def test_collision_monitor_output_is_private_to_relay(monkeypatch):
    module = load_launch('robot', monkeypatch)
    params = ROOT / 'repair_navigation/params/nav2_params.yaml'
    generated = Path(module._params_for('robot1', params, drive_gate=True))
    try:
        original = yaml.safe_load(params.read_text())['collision_monitor']['ros__parameters']
        changed = yaml.safe_load(generated.read_text())['collision_monitor']['ros__parameters']
        assert original['cmd_vel_out_topic'] == 'cmd_vel'
        assert changed.pop('cmd_vel_out_topic') == 'cmd_vel_monitored'
        original.pop('cmd_vel_out_topic')
        assert changed == original
    finally:
        generated.unlink()


@pytest.mark.parametrize('active', ['robot1,robot5', 'robot1,robot1', ''])
def test_isaac_navigation_requires_unique_spawned_subset(active):
    result = subprocess.run(
        [sys.executable, str(SIM / 'run_sim.py'), '--robots', 'robot1,robot2,robot3,robot4',
         '--navigation-robots', active], capture_output=True, text=True, check=False)
    assert result.returncode == 2
    assert 'nonempty, unique subset of spawned robots' in result.stderr


def test_sensor_settings_are_required_before_isaac_import(tmp_path, monkeypatch):
    (tmp_path / 'sensor_input.py').write_text('')
    monkeypatch.setenv('PYTHONPATH', str(tmp_path))
    result = subprocess.run(
        [sys.executable, str(SIM / 'run_sim.py'), '--sensor-odom'], capture_output=True,
        text=True, check=False)
    assert result.returncode == 2
    assert 'requires --sensor-config' in result.stderr


@pytest.mark.parametrize('fail', [False, True])
def test_sensor_lifecycle_closes_resources_in_order(tmp_path, monkeypatch, fail):
    import runpy
    from importlib.machinery import ModuleSpec
    from types import ModuleType, SimpleNamespace
    from unittest.mock import Mock

    import spawn

    events = []

    def stub(name, **attrs):
        module = ModuleType(name)
        module.__spec__ = ModuleSpec(name, loader=None)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)

    app = Mock()
    app.close.side_effect = lambda: events.append('kit close')
    app.is_running.side_effect = [True, False]
    world = Mock(current_time=1.0)
    world.is_playing.return_value = False
    world.reset.side_effect = lambda: events.append('world reset')
    monkeypatch.setattr(spawn, 'spawn_world', lambda _: world)
    monkeypatch.setattr(spawn, 'load_config', lambda: {
        'robots': [{'name': name, 'prim': f'/{name}'} for name in ('robot1', 'robot2', 'robot3', 'robot4')]})
    stub('isaacsim', SimulationApp=lambda _: app)
    stub('isaacsim.core.utils.extensions', enable_extension=Mock())
    stub('isaacsim.core.utils.stage', get_current_stage=Mock())
    manager = Mock()
    manager.deregister_callback.side_effect = lambda _: events.append('remove callback')
    def reset_during_step(**_kwargs):
        world.current_time = 0.1
        manager.register_callback.call_args.args[0]()

    world.step.side_effect = reset_during_step
    stub('isaacsim.core.simulation_manager', SimulationManager=manager,
         IsaacEvents=SimpleNamespace(POST_PHYSICS_STEP='post'))
    arm = Mock()
    arm.close.side_effect = lambda: events.append('arm close')
    stub('arm_link', ArmLink=lambda _: arm, ArmTask=Mock(), q_mul=Mock(), q_rot=Mock(),
         set_world_pose=Mock(), world_pose=Mock())
    stub('arm_motion', ArmMotion=Mock())

    def sensor(namespace, **_kwargs):
        if fail and namespace == 'robot2':
            raise RuntimeError('invalid test prim')
        instance = Mock()
        instance.close.side_effect = lambda: events.append(f'close {namespace}')
        instance.reset.side_effect = lambda: events.append(f'reset {namespace}')
        return instance

    stub('sensor_input', SensorInput=sensor)
    settings = dict(articulation_root='/test', imu_parent='/test', imu_frame='base_link',
                    wheel_names=['w1', 'w2', 'w3', 'w4'], angular_velocity_variance=[1] * 3,
                    linear_acceleration_variance=[1] * 3)
    config = tmp_path / 'verified.yaml'
    config.write_text(yaml.safe_dump({'robot1': settings, 'robot2': settings}))
    entry = SIM / 'run_sim.py'
    monkeypatch.setattr(sys, 'argv', [
        str(entry), '--navigation-robots', 'robot1,robot2', '--sensor-odom',
        '--sensor-config', str(config)])
    if fail:
        with pytest.raises(RuntimeError, match='invalid test prim'):
            runpy.run_path(str(entry), run_name='__main__')
        assert events == ['close robot1', 'kit close']
        manager.register_callback.assert_not_called()
    else:
        runpy.run_path(str(entry), run_name='__main__')
        assert events == ['world reset', 'reset robot1', 'reset robot2',
                          'reset robot1', 'reset robot2', 'remove callback',
                          *(['arm close'] * 4), 'close robot2', 'close robot1', 'kit close']
        topics = [call.args[1] for call in arm.node.create_publisher.call_args_list]
        assert topics == [f'/robot{n}/drive_mode' for n in range(1, 5)]
        published = arm.node.create_publisher.return_value.publish.call_args_list
        assert [call.args[0].data.partition(':')[0] for call in published] == [
            'sensor', 'sensor', 'parked', 'parked']
        manager.register_callback.assert_called_once()
        manager.deregister_callback.assert_called_once()


def test_physical_grasp_rejects_multiple_robots_before_isaac_import():
    result = subprocess.run(
        [sys.executable, str(SIM / 'run_sim.py'), '--grasp-mode', 'physics'],
        capture_output=True, text=True, check=False)
    assert result.returncode == 2
    assert 'physics requires exactly one selected robot' in result.stderr


@pytest.mark.parametrize('scenario', [
    'attach', 'transfer', 'lost_on_drive', 'missed_grasp', 'missed_place', 'cancel',
])
def test_arm_command_with_isaac_double(monkeypatch, scenario):
    import runpy
    from types import ModuleType, SimpleNamespace
    from unittest.mock import Mock

    import numpy as np

    import arm_link
    import arm_motion
    import physical_grasp

    cfg = load_config()
    robot = cfg['robots'][0]
    robot['base_prim'] = '/chassis'
    paths = {'item': '/wrench', 'onboard': '/onboard', 'tray': '/receiver', 'rack': '/rack'}
    robot['physical_paths'] = paths
    position = {'/chassis': np.zeros(3), '/onboard': np.array([-.2, 0., .4]),
                '/receiver': np.array([3., 1., .1]), '/rack': np.array([.6, .4, .1]),
                '/wrench': np.array([.6, .4, .102]), robot['tcp_prim']: np.zeros(3)}
    orientation = physical_grasp.yaw(0)
    world = SimpleNamespace(current_time=0.0)
    pub = Mock()
    node = Mock()
    node.create_publisher.return_value = pub
    ros = SimpleNamespace(ok=lambda: True, create_node=Mock(return_value=node),
                          spin_once=lambda *_args, **_kwargs: None)
    monkeypatch.setattr(arm_link, 'rclpy', ros)
    monkeypatch.setattr(arm_link, 'String', SimpleNamespace)

    def pose(path):
        return (position[path].copy(), orientation) if path in position else None

    monkeypatch.setattr(arm_link, 'world_pose', pose)
    monkeypatch.setattr(physical_grasp, 'world_pose', pose)
    monkeypatch.setattr(arm_link, '_valid', lambda path: path in position)
    kinematic = Mock()
    monkeypatch.setattr(arm_link, 'set_kinematic', kinematic)
    teleport = Mock(side_effect=lambda path, pos, _quat: position.update({path: pos}))
    monkeypatch.setattr(arm_link, 'set_world_pose', teleport)
    position[cfg['items']['wrench']['prim']] = position['/wrench'].copy()

    motion = Mock(world=world)
    motion.home.return_value = 'done'
    pinched = False
    loaded = False

    def goto(pos, _quat):
        tcp = robot['tcp_prim']
        if pinched:
            position['/wrench'] += pos - position[tcp]
        position[tcp] = pos.copy()
        return 'done'

    def gripper(close):
        nonlocal pinched, loaded
        if close:
            pinched = scenario != 'missed_grasp'
            loaded = pinched
        elif loaded:
            position['/wrench'][2] -= .015
            if scenario == 'missed_place':
                position['/wrench'][0] += 1.0
            loaded = False
            pinched = False
        return 'done'

    motion.goto.side_effect = goto
    motion.gripper.side_effect = gripper
    constructor = Mock(return_value=motion)
    monkeypatch.setattr(arm_motion, 'ArmMotion', constructor)
    kit = Mock()
    for name, attrs in {
        'isaacsim': {'SimulationApp': kit},
        'isaacsim.core.utils.extensions': {'enable_extension': Mock()},
        'graphs': {'build_robot_graph': Mock()},
    }.items():
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    argv = [str(SIM / 'run_sim.py'), '--robots', 'robot1']
    if scenario != 'attach':
        argv += ['--grasp-mode', 'physics']
    monkeypatch.setattr(sys, 'argv', argv)
    runtime = runpy.run_path(argv[0])
    arm = runtime['RobotArm'](world, robot, runtime['cfg'])
    kit.assert_called_once()
    constructor.assert_called_once_with(world, robot, runtime['cfg'])
    assert node.create_publisher.call_args.args[1] == '/robot1/arm_result'
    assert node.create_subscription.call_args.args[1] == '/robot1/arm_cmd'
    receive = node.create_subscription.call_args.args[2]

    def step():
        world.current_time += .1
        arm.step()

    def result(expected):
        for _ in range(100):
            step()
            if pub.publish.called:
                break
        else:
            pytest.fail('arm command never replied')
        assert pub.publish.call_args.args[0].data == expected
        pub.reset_mock()

    step()
    receive(SimpleNamespace(data='1 pick wrench'))
    if scenario == 'cancel':
        for _ in range(7):
            step()
        assert arm.task is not None
        move_count = motion.goto.call_count
        motion.home.side_effect = ['running', 'done']
        receive(SimpleNamespace(data='1 stop'))
        step()
        step()
        pub.publish.assert_not_called()
        result('1 fail stopped')
        assert motion.goto.call_count == move_count and not arm.held
    elif scenario == 'missed_grasp':
        result('1 fail verify_lift')
        assert not arm.held
    elif scenario == 'missed_place':
        result('1 fail verify_placement')
        assert not arm.held
    else:
        result('1 ok')
        if scenario != 'attach':
            assert arm.held['item'] == paths['item']
            assert np.linalg.norm(position['/wrench'] - position['/onboard']) < .025
            displacement = np.array([2.5, .8, 0.])
            position['/chassis'] += displacement
            position['/onboard'] += displacement
            if scenario != 'lost_on_drive':
                position['/wrench'] += displacement
        receive(SimpleNamespace(data='2 place tray'))
        if scenario == 'lost_on_drive':
            result('2 fail source_pose')
        else:
            result('2 ok')
            assert not arm.held
            if scenario == 'transfer':
                assert np.linalg.norm(position['/wrench'] - position['/receiver']) < .025

    if scenario == 'attach':
        assert arm.task_type is arm_link.ArmTask
        assert kinematic.call_args_list[0].args == (cfg['items']['wrench']['prim'], True)
        assert kinematic.call_args_list[-1].args == (cfg['items']['wrench']['prim'], False)
        assert teleport.called
    else:
        assert arm.task_type is physical_grasp.PhysicalGraspTask
        kinematic.assert_not_called()
        teleport.assert_not_called()


def test_pr40_inventory_and_routes_are_validation_only(tmp_path):
    from validation.pr40_config import BASE_CONFIG, load_cases, read_yaml, write_ros_config

    case_file = SIM / 'validation/pr40.yaml'
    cases = load_cases(case_file)
    write_ros_config(case_file, tmp_path)
    locations = read_yaml(tmp_path / 'locations.yaml')
    inventory = read_yaml(tmp_path / 'inventory.yaml')['inventory']
    assert [(case['item'], case['source']) for case in cases.values()] == [
        ('wrench', 'tool_rack'), ('drill', 'stock')]
    for case in cases.values():
        item = case['item']
        assert locations['items'][item]['pick_from'] == inventory[item]['location'] == case['source']
        assert inventory[item]['count'] == 1
    assert 'drill' not in read_yaml(BASE_CONFIG / 'inventory.yaml')['inventory']


def test_pr40_fake_dual_tray_pick_and_place(tmp_path, monkeypatch, capsys):
    import json
    import os
    import runpy
    from types import ModuleType, SimpleNamespace
    from unittest.mock import Mock

    import numpy as np

    import arm_link
    import perception_bridge as bridge
    from validation.pr40_config import BASE_CONFIG, read_yaml

    monkeypatch.setenv('COBOT3_FRONT_ARM_USD', str(tmp_path))
    monkeypatch.setattr(sys, 'argv', [str(SIM / 'run_sim.py'), '--robots', 'robot1,robot2',
                                     '--grasp-mode', 'physics', '--pr40-config',
                                     str(SIM / 'validation/pr40.yaml'), '--pr40-output', str(tmp_path)])
    kit = Mock()
    for name, attrs in {
        'isaacsim': {'SimulationApp': kit},
        'isaacsim.core.utils.extensions': {'enable_extension': Mock()},
        'graphs': {'build_robot_graph': Mock()},
        'physics_collision': {'CollisionAudit': Mock(side_effect=lambda *_a, **_kw:
            SimpleNamespace(unexpected_event_count=0, callback_errors=0, _subscription=None))},
    }.items():
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    nodes = {}

    def make_node(name):
        nodes[name] = Mock()
        return nodes[name]

    monkeypatch.setattr(arm_link, 'rclpy', SimpleNamespace(
        ok=lambda: True, create_node=make_node, spin_once=lambda *_a, **_kw: None))
    monkeypatch.setattr(arm_link, 'String', SimpleNamespace)
    runtime = runpy.run_path(sys.argv[0])
    world = SimpleNamespace(current_time=0.)
    poses = {}
    monkeypatch.setattr(bridge, 'world_pose', poses.get)
    arms, receivers, publishers = {}, {}, {}
    legs = []
    wrong_tray = {'robot1'}
    locations = read_yaml(BASE_CONFIG / 'locations.yaml')['locations']
    ident = np.array([1., 0., 0., 0.])
    mesh = np.array([[-.08, -.03, 0.], [.08, .03, .06]])

    for robot in runtime['cfg']['robots']:
        ns = robot['name']
        case = runtime['pr40_cases'][ns]
        robot.setdefault('prim', f'/World/{ns}')
        pg = bridge._isolated_module(SIM / 'perception/perception_grasp.py', ns)
        pg.own, _ = pg.parse_own(['--item', case['profile'], '--mode', 'perception',
                                  '--tray-mount', 'base', '--out', str(tmp_path)])
        pg.own.no_finger_sweep = True
        pg.own.base_tray_plate = .008
        pg.ITEM_PATH, pg.TRAY_PATH, pg.FIX_PREFIX = f'/{ns}/item', f'/{ns}/tray', f'/{ns}/fixture'
        pg.stage = lambda: SimpleNamespace(GetPrimAtPath=lambda path: path)
        pg.item_mesh_points_local = lambda _: mesh
        pg.grasp_diag = SimpleNamespace(PadGap=Mock(), quat_matrix=pg.grasp_diag.quat_matrix)
        pg.Monitor = lambda *_: SimpleNamespace(_sub=None, _sub2=None)
        original_run = pg.Run

        def fake_run(*args, audit, pg=pg, original_run=original_run, ns=ns):
            run = original_run(*args, audit=audit)
            legs.append((ns, run.pick_from, run.place_target))
            assert {'capture', 'close', 'lift', 'release', 'swing_back', 'verify'} <= set(dict(run.steps))
            assert audit is run.audit

            def tick():
                if run._cur_step() == 'release' and run.place_target == 'tray':
                    tray = pg.TRAY_PATH if ns not in wrong_tray else '/robot2/tray'
                    poses[pg.ITEM_PATH] = (poses[tray][0] + [0., 0., .008], ident)
                if run._cur_step() == 'verify':
                    run.end(True, 'pass')
                else:
                    run.i += 1

            # Keep the real #40 leg builder and its direction. Fake the Isaac ticks
            # and deliberately let the runner report success even on a wrong tray.
            run.tick = tick
            return run

        pg.Run = fake_run
        backend = object.__new__(bridge.PerceptionBackend)
        backend.world, backend.robot, backend.cfg, backend.case = world, robot, runtime['cfg'], case
        backend.pg = pg
        backend.output, backend.base_path = tmp_path / ns, '/' + ns
        backend.docks = {key: locations[case[key]] for key in ('source', 'destination')}
        poses[backend.base_path] = backend.initial_base = backend._dock_pose('source')
        poses[pg.TRAY_PATH] = backend.initial_tray = (poses[backend.base_path][0] + [0., 0., .4], ident)
        backend.support, backend.onboard = 'source', False
        backend.initial_env, backend.initial_body = [], []
        backend.placement = {'base_tray': {'inner_size_m': [.38, .50]}}
        backend.motion = Mock(home=Mock(return_value='done'), grip_hold=None)
        arms[ns] = runtime['RobotArm'](world, robot, runtime['cfg'], backend)
        node = nodes[f'isaac_arm_link_{ns}']
        assert node.create_publisher.call_args.args[1] == f'/{ns}/arm_result'
        assert node.create_subscription.call_args.args[1] == f'/{ns}/arm_cmd'
        receivers[ns] = node.create_subscription.call_args.args[2]
        publishers[ns] = node.create_publisher.return_value
    kit.assert_called_once()

    def steps(count=40):
        for _ in range(count):
            world.current_time += .1
            for arm in arms.values():
                arm.step()

    def reply(ns):
        return publishers[ns].publish.call_args.args[0].data

    steps(1)
    receivers['robot1'](SimpleNamespace(data='bad pick wrench'))
    steps()
    assert reply('robot1') == 'bad fail item_missing_from_own_tray'
    publishers['robot2'].publish.assert_not_called()
    assert not arms['robot1'].backend.onboard
    wrong_tray.clear()

    receivers['robot1'](SimpleNamespace(data='same pick wrench'))
    receivers['robot2'](SimpleNamespace(data='same pick drill'))
    steps()
    for ns, arm in arms.items():
        backend = arm.backend
        assert reply(ns) == 'same ok' and backend.onboard
        pg = backend.pg
        base = backend._dock_pose('destination')
        displacement = base[0] - poses[backend.base_path][0]
        poses[backend.base_path] = base
        for path in (pg.ITEM_PATH, pg.TRAY_PATH):
            poses[path] = (poses[path][0] + displacement, ident)

    item = arms['robot1'].backend.pg.ITEM_PATH
    saved = poses[item]
    poses[item] = poses['/robot2/tray']
    receivers['robot1'](SimpleNamespace(data='lost place tray'))
    steps()
    assert reply('robot1') == 'lost fail item_missing_from_own_tray'
    assert not any(pick_from == 'tray' for _, pick_from, _ in legs)
    poses[item] = saved

    for ns in receivers:
        receivers[ns](SimpleNamespace(data='same-place place tray'))
    steps()
    assert legs[-2:] == [('robot1', 'tray', 'support'), ('robot2', 'tray', 'support')]
    for ns, arm in arms.items():
        assert reply(ns) == 'same-place ok' and not arm.backend.onboard

    events = [json.loads(line.split('] ', 1)[1]) for line in capsys.readouterr().out.splitlines()
              if line.startswith('[pr40_grasp] {')]
    overlaps = {}
    for cid in ('same', 'same-place'):
        active = [event for event in events if event['cmd'] == cid]
        overlaps[cid] = {}
        for clock in ('sim_s', 'wall_monotonic_s'):
            overlap = (min(e[clock] for e in active if e['event'] == 'end')
                       - max(e[clock] for e in active if e['event'] == 'start'))
            assert overlap > 0
            overlaps[cid][clock] = overlap
    if os.environ.get('EXPERIMENT_RUN_DIR'):
        output = Path(os.environ['EXPERIMENT_RUN_DIR']) / 'fake_tray_timing.json'
        output.write_text(json.dumps({'events': events, 'overlap_seconds': overlaps}, indent=2) + '\n')
