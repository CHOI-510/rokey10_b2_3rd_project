"""CPU unit tests for the one-command 60 Hz GUI 7-step demo runner."""

import importlib.util
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[2]


def _load_runner():
    path = ROOT / 'tools/demo/run_final_demo.py'
    spec = importlib.util.spec_from_file_location('run_final_demo', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_build_launch_command_defaults_and_options(tmp_path):
    runner = _load_runner()
    parser = runner.build_parser()
    args = parser.parse_args([])
    cmd = runner.build_launch_command(
        args,
        db_path=tmp_path / 'demo.db',
        telemetry_file=tmp_path / 'telemetry.json',
        toolbox_weights=tmp_path / 'tb.pt',
        retail_weights=tmp_path / 'rt.pt',
        weights=tmp_path / 'base.pt',
    )
    assert cmd[:4] == ['ros2', 'launch', 'repair_bringup', 'up.launch.py']
    kv = dict(item.split(':=', 1) for item in cmd[4:])
    assert kv['layout'] == 'solo'
    assert kv['host'] == 'gpu_a'
    assert kv['robots'] == 'robot1,robot2,robot3'
    assert kv['sensor_odom'] == 'false'
    assert kv['lidar_icp'] == 'false'
    assert kv['cooperative_transport'] == 'true'
    assert kv['toolbox_direct_approach'] == 'true'
    assert kv['toolbox_supply_only'] == 'true'
    assert kv['apply_demo_inventory'] == 'true'
    assert kv['gui'] == 'true'
    assert kv['web'] == 'false'
    assert kv['stock_validation'] == 'true'
    assert kv['nav2_params_file'] == str(ROOT / 'robotics/repair_navigation/params/nav2_omni_60hz.yaml')
    assert '--physics-lidar' in kv['isaac_args']
    assert '--headless' not in kv['isaac_args']
    assert args.keep_open is True

    args_hl = parser.parse_args([
        '--headless', '--web', '--no-gui', '--no-stock-validation', '--exit-on-complete',
        '--nav2-params-file', str(tmp_path / 'custom_nav2.yaml'),
    ])
    cmd_hl = runner.build_launch_command(
        args_hl,
        db_path=tmp_path / 'demo2.db',
        telemetry_file=tmp_path / 'telemetry2.json',
        toolbox_weights=tmp_path / 'tb.pt',
        retail_weights=tmp_path / 'rt.pt',
        weights=tmp_path / 'base.pt',
        nav2_params_file=args_hl.nav2_params_file,
    )
    kv_hl = dict(item.split(':=', 1) for item in cmd_hl[4:])
    assert kv_hl['gui'] == 'false'
    assert kv_hl['web'] == 'true'
    assert kv_hl['stock_validation'] == 'false'
    assert kv_hl['nav2_params_file'] == str(tmp_path / 'custom_nav2.yaml')
    assert '--headless' in kv_hl['isaac_args']
    assert args_hl.keep_open is False


def test_build_launch_env_sets_defaults_and_overrides(tmp_path):
    runner = _load_runner()
    args = runner.build_parser().parse_args(['--domain', '142'])
    env = runner.build_launch_env(
        args,
        repo_root=ROOT,
        isaac_dir=tmp_path / 'isaac',
        vision_python=tmp_path / 'vpy',
        base_env={'PATH': '/usr/bin'},
    )
    assert env['ROS_DOMAIN_ID'] == '142'
    assert env['DISPLAY'] == ':1'
    assert env['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    assert env['FASTRTPS_DEFAULT_PROFILES_FILE'] == str(ROOT / 'fastdds_whitelist.xml')
    assert env['REPAIR_ARM_WALL_TIMEOUT'] == '240.0'
    assert env['REPAIR_DETECT_TIMEOUT'] == '120.0'
    assert env['ISAAC_DIR'] == str(tmp_path / 'isaac')
    assert env['REPAIR_VISION_PYTHON'] == str(tmp_path / 'vpy')

    orch_env: dict[str, str] = {'ROS_DOMAIN_ID': '136'}
    runner.apply_orchestrator_env(args, repo_root=ROOT, environ=orch_env)
    assert orch_env['ROS_DOMAIN_ID'] == '142'
    assert orch_env['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    assert orch_env['FASTRTPS_DEFAULT_PROFILES_FILE'] == str(ROOT / 'fastdds_whitelist.xml')


def test_step_triggers_and_subrange_helpers():
    runner = _load_runner()
    assert runner.corridor_trigger_reached(1, (-8.5, -5.9), 1) is True
    assert runner.corridor_trigger_reached(1, (-8.5, -6.1), 1) is False
    assert runner.corridor_trigger_reached(0, (-8.5, -5.0), 1) is False
    assert runner.corridor_trigger_reached(1, None, 1) is False

    snap = {
        'sessions': [
            {'wp': 'lift_1', 'handoffs': ['toolbox_A']},
            {'wp': 'lift_2', 'handoffs': ['stock_box_l', 'toolbox_B']},
        ]
    }
    assert runner.has_session_handoff(snap, 'lift_1', 'toolbox_A') is True
    assert runner.has_session_handoff(snap, 'lift_1', 'toolbox_B') is False
    assert runner.has_session_handoff(snap, 'lift_2', 'toolbox_B') is True

    assert runner.selected_steps(1, 7) == [1, 2, 3, 4, 5, 6, 7]
    assert runner.selected_steps(5, 6) == [5, 6]
    with pytest.raises(ValueError, match='Invalid step range'):
        runner.selected_steps(6, 5)
