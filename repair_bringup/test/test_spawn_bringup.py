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
