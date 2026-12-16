"""CPU contracts for selectable V2 runtime stages and unchanged operating defaults."""

from pathlib import Path

import pytest
import yaml

from repair_common.config_loader import ConfigLoader
from repair_common.nav_profile import apply_profile

ROOT = Path(__file__).resolve().parents[2]


def test_anticipatory_profile_keeps_stop_and_matches_smoother():
    src = ROOT / 'robotics/repair_navigation/params/nav2_params.yaml'
    params = yaml.safe_load(src.read_text(encoding='utf-8'))
    document = ConfigLoader(ROOT / 'repair_common/config').load('safety/navigation.yaml')
    apply_profile(params, document, 'anticipatory')
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    smoother = params['velocity_smoother']['ros__parameters']
    assert [mppi['vx_max'], mppi['vy_max'], mppi['wz_max']] == smoother['max_velocity']
    monitor = params['collision_monitor']['ros__parameters']
    assert monitor['Stop']['enabled'] and monitor['source_timeout'] > 0
    local = params['local_costmap']['local_costmap']['ros__parameters']
    assert local['width'] == 10 and mppi['time_steps'] * mppi['model_dt'] == pytest.approx(3.2)


def test_anticipatory_profile_rejects_horizon_outside_costmap():
    src = ROOT / 'robotics/repair_navigation/params/nav2_params.yaml'
    params = yaml.safe_load(src.read_text(encoding='utf-8'))
    document = ConfigLoader(ROOT / 'repair_common/config').load('safety/navigation.yaml')
    document['profiles']['anticipatory']['local_window_m'] = 5
    with pytest.raises(ValueError, match='horizon'):
        apply_profile(params, document, 'anticipatory')


def test_standalone_grasp_requires_explicit_recorded_pose(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(ROOT / 'isaacpjt/repair_shop'))
    from standalone_plan import read_plan
    from spawn import load_config

    path = tmp_path / 'standalone.yaml'
    path.write_text('start_at: tool_rack\nstages: [{skill: grasp, item: toolbox_A}]\n', encoding='utf-8')
    with pytest.raises(ValueError, match='recorded pose'):
        read_plan(path, load_config('pocket'))
    path.write_text('start_at: toolbox_scan\nstages: [{skill: front_scan}]\n', encoding='utf-8')
    assert read_plan(path, load_config('pocket'))['stages'][0]['skill'] == 'front_scan'
    assert load_config()['unified_env']['robot_hardware']['pedestal'] == 'column'
    assert load_config('pocket')['unified_env']['robot_hardware']['pedestal'] == 'tray'
