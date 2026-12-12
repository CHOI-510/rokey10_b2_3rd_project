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
        ns='robot4', use_fake='false', fake_nav='', sensor_odom='true',
        wheel_kinematics_file=str(ROOT / 'repair_navigation/params/wheel_kinematics.yaml'))
    with pytest.raises(RuntimeError, match='verified wheel_names'):
        module._setup(context)
