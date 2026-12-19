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
    context.launch_configurations.update(robots=selection, encounter_yield='false',
                                         cooperative_transport='false')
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
        assert entry['spawn'] == pytest.approx([home[key] for key in ('x', 'y', 'yaw')], abs=1e-3)
    actual_home_spacing = min(
        dist([locations[robots[a['name']]['home']][key] for key in ('x', 'y')],
             [locations[robots[b['name']]['home']][key] for key in ('x', 'y')])
        for a, b in combinations(spawns, 2)
    )
    assert min(dist(a['spawn'][:2], b['spawn'][:2]) for a, b in combinations(spawns, 2)) \
        == pytest.approx(actual_home_spacing)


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


def test_multi_robot_encounter_yield_supports_two_to_four_robots(monkeypatch):
    module = load_launch('pc_a', monkeypatch)
    monkeypatch.setattr(
        module, 'get_package_share_directory',
        lambda pkg: str(ROOT / 'robotics' / pkg) if pkg == 'repair_navigation' else str(ROOT / pkg),
    )
    context = LaunchContext()
    context.launch_configurations.update(robots='robot1,robot2,robot3', encounter_yield='true',
                                         encounter_safety_verified='true', fake_nav='', use_fake='false',
                                         cooperative_transport='false')
    setup = next(action for action in module.generate_launch_description().entities
                 if isinstance(action, OpaqueFunction))
    actions = setup.execute(context)
    coord = actions[0]
    assert coord.node_executable == 'encounter_coordinator'
    context_one = LaunchContext()
    context_one.launch_configurations.update(robots='robot1', encounter_yield='true',
                                             encounter_safety_verified='true', fake_nav='', use_fake='false')
    with pytest.raises(RuntimeError, match='2대 이상'):
        setup.execute(context_one)


def test_ground_truth_amcl_params_are_isolated(monkeypatch):
    module = load_launch('robot', monkeypatch)
    params = ROOT / 'robotics/repair_navigation/params/nav2_params.yaml'
    first = Path(module._params_for('robot3', params))
    second = Path(module._params_for('robot3', params))
    try:
        assert first != second
        pose = yaml.safe_load(first.read_text())['amcl']['ros__parameters']['initial_pose']
        locations = yaml.safe_load((ROOT / 'repair_common/config/locations.yaml').read_text())['locations']
        home = locations[yaml.safe_load((ROOT / 'repair_common/config/robots.yaml').read_text())
                         ['robots']['robot3']['home']]
        assert pose == {**{key: home[key] for key in ('x', 'y', 'yaw')}, 'z': 0.0}
    finally:
        first.unlink()
        second.unlink()


def test_sensor_launch_rejects_unverified_wheels(monkeypatch):
    module = load_launch('robot', monkeypatch)
    context = LaunchContext()
    context.launch_configurations.update(
        ns='robot4', use_fake='false', fake_nav='', nav='true', manip='false',
        sensor_odom='true', require_sim_mode='true',
        lidar_icp='false',
        wheel_kinematics_file=str(ROOT / 'robotics/repair_navigation/params/wheel_kinematics.yaml'))
    with pytest.raises(RuntimeError, match='verified wheel_names'):
        module._setup(context)


def test_collision_monitor_output_is_private_to_relay(monkeypatch):
    module = load_launch('robot', monkeypatch)
    params = ROOT / 'robotics/repair_navigation/params/nav2_params.yaml'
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
    stub('arm_link', ArmLink=lambda _: arm, ArmTask=Mock(), HomeTimer=Mock(), home_result=Mock(), q_inv=Mock(), q_mul=Mock(), q_rot=Mock(),
         robot_base_path=Mock(),
         set_world_pose=Mock(), toolbox_slot_seated=Mock(), world_pose=Mock(return_value=None))
    stub('arm_motion', ArmMotion=Mock())
    monkeypatch.delitem(sys.modules, "bridges.manipulator_bridge", raising=False)
    monkeypatch.delitem(sys.modules, "bridges.skill_registry", raising=False)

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
        topics = [call.args[1] for call in arm.node.create_publisher.call_args_list
                  if call.args[1].endswith('/drive_mode')]
        assert topics == [f'/robot{n}/drive_mode' for n in range(1, 5)]
        published = arm.node.create_publisher.return_value.publish.call_args_list
        assert [call.args[0].data.partition(':')[0] for call in published] == [
            'sensor', 'sensor', 'parked', 'parked']
        manager.register_callback.assert_called_once()
        manager.deregister_callback.assert_called_once()


@pytest.mark.parametrize('use_fake,real', [('false', 'lift_1,lift_2,car_1,car_2'), ('true', '')])
def test_pc_a_includes_equipment_by_default(use_fake, real, monkeypatch):
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch.utilities import perform_substitutions

    entities = load_launch('pc_a', monkeypatch).generate_launch_description().entities
    default = {a.name: a for a in entities if isinstance(a, DeclareLaunchArgument)}['equipment']
    include = next(a for a in entities if isinstance(a, IncludeLaunchDescription))
    context = LaunchContext()
    context.launch_configurations.update(use_fake=use_fake)
    assert perform_substitutions(context, default.default_value) == 'true'
    context.launch_configurations['equipment'] = 'true'
    assert include.condition.evaluate(context)
    assert perform_substitutions(context, [dict(include.launch_arguments)['real']]) == real
    context.launch_configurations['equipment'] = 'false'
    assert not include.condition.evaluate(context)


def feature_context(module, **overrides):
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions

    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(context, action.default_value)
    context.launch_configurations.update(overrides)
    return context


def test_robot_launch_wires_isolated_escape_and_vision(monkeypatch, tmp_path):
    module = load_launch('robot', monkeypatch)
    nav = ROOT / 'robotics/repair_navigation'
    monkeypatch.setattr(module, 'get_package_share_directory', lambda package: str(nav))
    monkeypatch.setattr(module, 'Node', lambda **options: options)
    monkeypatch.setattr(module.tempfile, 'tempdir', str(tmp_path))
    context = feature_context(
        module, sensor_odom='true', isolated_local_escape='true',
        isolated_escape_body_bounds='[-0.47,-0.40,0.47,0.40]',
        wheel_kinematics_file=str(nav / 'params/robot1_wheel_kinematics_lateral_validation.yaml'),
        forward_vision='true', vision_slowdown='true', nav_vision_weights='/models/nav.pt', manip='false')
    actions = module._setup(context)
    nodes = {action.get('name', action['executable']): action
             for action in actions[-1].get_sub_entities() if isinstance(action, dict)}
    escape = nodes['escape_collision_monitor']
    assert escape['remappings'] == [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    config = yaml.safe_load(Path(escape['parameters'][0]).read_text())
    params = config['/**/escape_collision_monitor']['ros__parameters']
    assert params['cmd_vel_in_topic'] == 'cmd_vel_escape'
    assert params['cmd_vel_out_topic'] == 'cmd_vel_escape_monitored'
    assert params['state_topic'] != 'collision_monitor_state'
    assert nodes['lifecycle_manager_escape']['parameters'][0]['node_names'] == ['escape_collision_monitor']
    normal = yaml.safe_load(next(tmp_path.glob('repair_nav2_*.yaml')).read_text())
    monitor = normal['collision_monitor']['ros__parameters']
    assert monitor['cmd_vel_out_topic'] == 'cmd_vel_monitored'
    assert monitor['state_topic'] == 'collision_monitor_state'
    assert monitor['Stop']['enabled'] and monitor['scan']['enabled'] and monitor['source_timeout'] > 0
    move = nodes['move_to_server']['parameters'][-1]
    assert move['drive_gate'] and move['sensor_odom'] and move['isolated_local_escape'] and move['vision_slowdown']
    assert move['isolated_escape_body_bounds'] == [-0.47, -0.4, 0.47, 0.4]
    detector = nodes['nav_camera_detector']['parameters'][0]
    assert detector['robot_namespace'] == 'robot1'
    assert detector['rgb_topic'] == '/robot1/nav_cam/rgb'
    assert detector['model_path'] == '/models/nav.pt'


def test_up_passes_sensor_and_rgbd_to_paired_launches(monkeypatch):
    module = load_launch('up', monkeypatch)
    monkeypatch.setattr(module, '_repo_root', lambda: ROOT)
    monkeypatch.setattr(module, 'ExecuteProcess', lambda **options: options)
    monkeypatch.setattr(module, '_launch', lambda pkg, name, args: (pkg, name, args))
    context = feature_context(module, host='gpu_a', layout='two', robots='robot1',
                              sensor_odom='true', forward_vision='true', vision_slowdown='true',
                              wait_ready='false', isaac_args='--sensor-config /sensors.yaml')
    actions = module.setup(context)
    isaac = next(action['cmd'] for action in actions if isinstance(action, dict))
    assert isaac[2:] == ['--sensor-config', '/sensors.yaml', '--robots', 'robot1',
                         '--tray-profile', 'pocket', '--sensor-odom', '--nav-camera-depth']
    robot = next(action[2] for action in actions if isinstance(action, tuple) and action[1] == 'robot.launch.py')
    assert robot['sensor_odom'] == robot['forward_vision'] == robot['vision_slowdown'] == 'true'
    context.launch_configurations.update(robots='robot1,robot2', isolated_local_escape='true')
    actions_multi = module.setup(context)
    assert any(isinstance(a, tuple) and a[1] == 'robot.launch.py' for a in actions_multi)


@pytest.mark.parametrize('selected', [False, True])
def test_system_scan_recovery_arguments(monkeypatch, tmp_path, selected):
    import runpy
    from types import SimpleNamespace

    nav = ROOT / 'robotics/repair_navigation'
    nav_yaml = nav / 'params/nav2_sensor_obstacle.yaml'
    move_yaml = tmp_path / 'move-to.yaml'
    move_yaml.write_text('/robot1/move_to_server:\n  ros__parameters:\n    scan_boundary_inset_m: 0.02\n')
    monkeypatch.setitem(sys.modules, 'overlay', SimpleNamespace(verify=lambda _root: None))
    argv = [str(ROOT / 'tools/system_v2/run.py'), 'system', '--robots', '1']
    if selected:
        argv += [
            '--sensor-config', str(SIM / 'config/robot1_sensor_input_initial.yaml'),
            '--wheel-kinematics-file', str(nav / 'params/robot1_wheel_kinematics_initial.yaml'),
            '--scan-refine', '--terminal-recovery', '--nav-profile', 'anticipatory',
            '--nav2-params-file', str(nav_yaml), '--move-to-params-file', str(move_yaml),
        ]
    monkeypatch.setattr(sys, 'argv', argv)
    wrapper = runpy.run_path(argv[0])
    sent = []
    monkeypatch.setattr(wrapper['os'], 'execvp', lambda _binary, args: sent.extend(args))
    monkeypatch.setenv('ROS_DOMAIN_ID', '136')
    wrapper['main']()
    assert sent[:4] == ['ros2', 'launch', 'repair_bringup', 'up.launch.py']

    up = load_launch('up', monkeypatch)
    monkeypatch.setattr(up, '_launch', lambda pkg, name, args: (pkg, name, args))
    setup_args = dict(arg.split(':=', 1) for arg in sent[4:])
    context = feature_context(up, isaac='false', wait_ready='false', **setup_args)
    robot_args = next(args for _, name, args in
                      (action for action in up.setup(context) if isinstance(action, tuple))
                      if name == 'robot.launch.py')
    assert robot_args['scan_refine'] == str(selected).lower()
    assert robot_args['terminal_recovery'] == ('true' if selected else '')
    assert robot_args['nav2_params_file'] == (str(nav_yaml) if selected else '')
    assert robot_args['move_to_params_file'] == (str(move_yaml) if selected else '')

    robot = load_launch('robot', monkeypatch)
    monkeypatch.setattr(robot, 'get_package_share_directory', lambda _package: str(nav))
    monkeypatch.setattr(robot, 'Node', lambda **options: options)
    monkeypatch.setattr(robot.tempfile, 'tempdir', str(tmp_path))
    actions = robot._setup(feature_context(robot, **robot_args))
    move = next(action['parameters'] for action in actions[-1].get_sub_entities()
                if isinstance(action, dict) and action['executable'] == 'move_to_server')
    assert move[-1]['drive_gate'] is True
    assert move[-1]['isolated_local_escape'] is False
    assert 'isolated_escape_body_bounds' not in move[-1]
    assert move[-1].get('terminal_recovery') is (True if selected else None)
    assert move[:-1] == ([str(move_yaml)] if selected else [])
    params = yaml.safe_load(next(tmp_path.glob('repair_nav2_*.yaml')).read_text())
    assert params['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] == 'cmd_vel_monitored'
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert mppi['vx_max'] == (0.8 if selected else 1.4)


def test_custom_nav2_parameters_require_live_lidar_stop(monkeypatch, tmp_path):
    robot = load_launch('robot', monkeypatch)
    source = ROOT / 'robotics/repair_navigation/params/nav2_sensor_obstacle.yaml'
    config = yaml.safe_load(source.read_text())
    config['collision_monitor']['ros__parameters']['scan']['source_timeout'] = 0.0
    custom = tmp_path / 'nav2.yaml'
    custom.write_text(yaml.safe_dump(config))
    with pytest.raises(RuntimeError, match='normal LiDAR Stop'):
        robot._params_for('robot1', custom, drive_gate=True)


def test_custom_nav2_uses_common_footprint_without_replacing_other_settings(monkeypatch, tmp_path):
    import json

    robot = load_launch('robot', monkeypatch)
    source = ROOT / 'robotics/repair_navigation/params/nav2_params.yaml'
    params = yaml.safe_load(source.read_text())
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['footprint'] = '[[1,1],[1,-1],[-1,-1],[-1,1]]'
    custom = tmp_path / 'custom.yaml'
    custom.write_text(yaml.safe_dump(params))
    monkeypatch.setattr(robot.tempfile, 'tempdir', str(tmp_path))
    generated = yaml.safe_load(Path(robot._params_for('robot2', custom, drive_gate=True)).read_text())
    common = robot.ConfigLoader().load('safety/navigation.yaml')['footprint_m']
    for name in ('local_costmap', 'global_costmap'):
        assert json.loads(generated[name][name]['ros__parameters']['footprint']) == common
    assert generated['controller_server'] == params['controller_server']
