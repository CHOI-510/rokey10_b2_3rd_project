"""CPU contracts for selectable V2 runtime stages and unchanged operating defaults."""

from pathlib import Path
import os
import runpy
import sys

import pytest
import yaml

from repair_common.config_loader import ConfigLoader
from repair_common.nav_profile import apply_profile

ROOT = Path(__file__).resolve().parents[2]


def test_navigation_vision_dispatches_d455_for_requested_robot(monkeypatch, tmp_path):
    weights = tmp_path / 'nav.pt'
    weights.touch()
    script = str(ROOT / 'tools/system_v2/run.py')
    monkeypatch.setattr(sys, 'argv', [script, 'vision', '--role', 'navigation',
                                     '--robot', 'robot2', '--weights', str(weights)])
    launched = []
    monkeypatch.setattr(os, 'execvp', lambda _, argv: launched.extend(argv))
    with pytest.raises(SystemExit) as result:
        runpy.run_path(script, run_name='__main__')
    assert result.value.code is None
    assert launched[:4] == ['ros2', 'run', 'repair_navigation_vision', 'nav_camera_detector']
    assert 'rgb_topic:=/robot2/nav_cam/rgb' in launched
    assert f'model_path:={weights}' in launched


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
    assert load_config()['unified_env']['robot_hardware']['pedestal'] == 'tray'    # 기본 = Pocket
    assert load_config('stable')['unified_env']['robot_hardware']['pedestal'] == 'column'
    assert load_config('pocket')['unified_env']['robot_hardware']['pedestal'] == 'tray'


def test_operating_bumper_routes_reject_unverified_and_unknown_destinations():
    from repair_common.config_loader import bumper_route_zones

    config = ConfigLoader(ROOT / 'repair_common/config')
    policy = config.load('cooperative_policy.yaml')
    locations = config.load('locations.yaml')
    assert bumper_route_zones(policy, locations, 'coop_stage_leader', 'lift_1_tray') == [
        'bumper_route_west', 'bumper_route_road', 'bumper_route_rack',
    ]
    assert bumper_route_zones(policy, locations, 'coop_stage_leader', 'lift_2_tray') == [
        'bumper_route_west', 'bumper_route_road', 'bumper_route_road_east', 'bumper_route_rack_2',
    ]
    with pytest.raises(ValueError, match='미등록 범퍼 수령'):
        bumper_route_zones(policy, locations, 'coop_stage_leader', 'waste')
    with pytest.raises(ValueError, match='작업장과 다름'):
        bumper_route_zones(policy, locations, 'coop_stage_leader', 'lift_1_tray', workplace='lift_2')
    with pytest.raises(ValueError, match='미등록 범퍼 픽업'):
        bumper_route_zones(policy, locations, 'unknown', 'lift_1_tray')


@pytest.mark.parametrize('robot', ('robot1', 'robot2', 'robot3', 'robot4'))
def test_existing_camera_topics_for_each_namespace(robot):
    from repair_common import names

    topics = {
        names.NAV_CAM_RGB: 'nav_cam/rgb', names.NAV_CAM_DEPTH: 'nav_cam/depth',
        names.NAV_CAM_INFO: 'nav_cam/camera_info', names.NAV_CAM_DETECTIONS: 'nav_cam/detections',
        names.ISAAC_WRIST_RGB: 'wrist_cam/rgb', names.ISAAC_WRIST_DEPTH: 'wrist_cam/depth',
        names.ISAAC_WRIST_INFO: 'wrist_cam/camera_info', names.ISAAC_WRIST_OBSERVE: 'wrist_cam/observe',
        names.TOOLBOX_RGB: 'wrist_cam/toolbox_rgb', names.TOOLBOX_DEPTH: 'wrist_cam/toolbox_depth',
        names.TOOLBOX_INFO: 'wrist_cam/toolbox_info', names.TOOLBOX_OBSERVE: 'wrist_cam/toolbox_observe',
        names.TOOLBOX_STATUS: 'wrist_cam/toolbox_status',
    }
    assert len(topics) == 13
    for topic, expected in topics.items():
        assert names.ns(robot, topic) == f'/{robot}/{expected}'


def test_isaac_and_ros_read_the_same_override(monkeypatch, tmp_path):
    import importlib.util
    import shutil

    shutil.copytree(ROOT / 'repair_common/config', tmp_path / 'common')
    monkeypatch.setenv('REPAIR_CONFIG_DIR', str(tmp_path / 'common'))
    spec = importlib.util.spec_from_file_location('shop_config', ROOT / 'isaacpjt/repair_shop/shop_config.py')
    shop = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(shop)
    assert shop.config.directory == ConfigLoader().directory == tmp_path / 'common'
    assert shop.load_robot_instances()[3]['name'] == 'robot4'
    assert shop.load_common('safety/navigation.yaml') == ConfigLoader().load('safety/navigation.yaml')
    assert 'image_suffix' not in ConfigLoader().load('vision/streams.yaml')['navigation']
    assert shop.load_common('vision/streams.yaml')['navigation']['image_suffix'] == shop.names.NAV_CAM_RGB
