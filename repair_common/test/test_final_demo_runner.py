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
    assert '--render-every 2' in kv['isaac_args']
    assert '--nav-camera' in kv['isaac_args']
    assert '--gui-view demo_top' in kv['isaac_args']
    assert '--headless' not in kv['isaac_args']
    assert args.keep_open is True

    args_hl = parser.parse_args([
        '--headless', '--web', '--no-gui', '--no-stock-validation', '--exit-on-complete',
        '--render-every', '1', '--no-nav-camera',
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
    assert '--render-every' not in kv_hl['isaac_args']
    assert '--nav-camera' not in kv_hl['isaac_args']
    assert '--gui-view' not in kv_hl['isaac_args']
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
    assert env['COBOT3_SEG13_PYTHON'] == str(tmp_path / 'vpy')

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
    assert runner.parse_skip_steps('1,3') == frozenset({1, 3})
    assert runner.parse_skip_steps('') == frozenset()
    for bad in ('0', '8', 'x'):
        with pytest.raises(Exception, match='step'):
            runner.parse_skip_steps(bad)
    assert runner.build_parser().parse_args(['--skip-steps', '1,3']).skip_steps == frozenset({1, 3})
    with pytest.raises(ValueError, match='Invalid step range'):
        runner.selected_steps(6, 5)


def test_multi_pc_layout_selects_host_roles_and_required_assets(tmp_path):
    runner = _load_runner()
    parser = runner.build_parser()
    assert runner.host_roles('solo', 'gpu_a') == ['sim', 'nav', 'arm', 'vision', 'control']
    assert runner.host_roles('three', 'gpu_b') == ['vision']
    assert runner.host_roles('three', 'ops') == ['control']
    with pytest.raises(ValueError, match='has no host'):
        runner.host_roles('solo', 'ops')
    with pytest.raises(ValueError, match='Unknown layout'):
        runner.host_roles('four', 'gpu_a')

    ops = parser.parse_args(['--layout', 'three', '--host', 'ops', '--launch-only',
                             '--db-path', str(tmp_path / 'ops.db')])
    paths = runner.resolve_runtime_paths(ops)          # control only: no Isaac, vision or weights needed here
    cmd = runner.build_launch_command(
        ops, db_path=paths['db_path'], telemetry_file=paths['telemetry_file'],
        toolbox_weights=paths['toolbox_weights'], retail_weights=paths['retail_weights'],
        weights=paths['weights'], nav2_params_file=paths['nav2_params_file'])
    kv = dict(item.split(':=', 1) for item in cmd[4:])
    assert kv['layout'] == 'three' and kv['host'] == 'ops'
    assert kv['toolbox_supply_only'] == 'true' and kv['cooperative_transport'] == 'true'

    vision = parser.parse_args(['--layout', 'three', '--host', 'gpu_b', '--launch-only',
                                '--vision-python', str(tmp_path / 'missing_python')])
    with pytest.raises(FileNotFoundError, match='REPAIR_VISION_PYTHON'):
        runner.resolve_runtime_paths(vision)


def test_no_suction_spawns_two_grippers_without_stock_validation(tmp_path):
    runner = _load_runner()
    assert runner.demo_robots(True) == ('robot1', 'robot2', 'robot3')
    assert runner.demo_robots(False) == ('robot1', 'robot2')
    args = runner.build_parser().parse_args(['--no-suction'])
    cmd = runner.build_launch_command(
        args, db_path=tmp_path / 'd.db', telemetry_file=tmp_path / 't.json',
        toolbox_weights=tmp_path / 'tb.pt', retail_weights=tmp_path / 'rt.pt', weights=tmp_path / 'w.pt')
    kv = dict(item.split(':=', 1) for item in cmd[4:])
    assert kv['robots'] == 'robot1,robot2'
    assert kv['stock_validation'] == 'false'
    assert kv['device'] == 'cpu'
    args.vision_device = 'cuda:0'
    assert 'device:=cuda:0' in runner.build_launch_command(
        args, db_path=tmp_path / 'd.db', telemetry_file=tmp_path / 't.json',
        toolbox_weights=tmp_path / 'tb.pt', retail_weights=tmp_path / 'rt.pt', weights=tmp_path / 'w.pt')
    assert kv['cooperative_transport'] == 'true'


def test_resume_supplied_starts_with_the_toolbox_delivered(tmp_path):
    runner = _load_runner()
    args = runner.build_parser().parse_args(['--no-suction', '--resume-supplied', '--start-step', '5'])
    cmd = runner.build_launch_command(
        args, db_path=tmp_path / 'demo.db', telemetry_file=tmp_path / 'telemetry.json',
        toolbox_weights=tmp_path / 'tb.pt', retail_weights=tmp_path / 'rt.pt', weights=tmp_path / 'base.pt',
    )
    kv = dict(item.split(':=', 1) for item in cmd[4:])
    assert kv['preloaded_handoffs'] == 'lift_1:toolbox_A'
    assert '--preplace toolbox_A=1.6664,2.5439,0.455' in kv['isaac_args']
    assert '--park-vehicle car_1=lift_1 --park-vehicle car_2=lift_2' in kv['isaac_args']
    assert kv['equipment_start'] == 'car_1:lift_1,car_2:lift_2'

    plain = runner.build_launch_command(
        runner.build_parser().parse_args(['--no-suction']), db_path=tmp_path / 'demo.db',
        telemetry_file=tmp_path / 'telemetry.json', toolbox_weights=tmp_path / 'tb.pt',
        retail_weights=tmp_path / 'rt.pt', weights=tmp_path / 'base.pt',
    )
    plain_kv = dict(item.split(':=', 1) for item in plain[4:])
    assert 'preloaded_handoffs' not in plain_kv and '--preplace' not in plain_kv['isaac_args']
    assert 'equipment_start' not in plain_kv and '--park-vehicle' not in plain_kv['isaac_args']


def test_shortcut_options_reject_unsupported_combinations():
    runner = _load_runner()
    for argv in (['--resume-supplied'], ['--resume-supplied', '--start-step', '4'], ['--parallel-cleanup'],
                 ['--resume-cleaned', '--start-step', '6'],
                 ['--resume-cleaned', '--resume-supplied', '--start-step', '7']):
        with pytest.raises(SystemExit):
            runner.main(argv)


def test_resume_cleaned_starts_with_toolbox_b_on_lift_2(tmp_path):
    runner = _load_runner()
    args = runner.build_parser().parse_args(['--no-suction', '--resume-cleaned', '--start-step', '7'])
    cmd = runner.build_launch_command(
        args, db_path=tmp_path / 'demo.db', telemetry_file=tmp_path / 'telemetry.json',
        toolbox_weights=tmp_path / 'tb.pt', retail_weights=tmp_path / 'rt.pt', weights=tmp_path / 'base.pt',
    )
    kv = dict(item.split(':=', 1) for item in cmd[4:])
    assert kv['preloaded_handoffs'] == 'lift_2:toolbox_B'
    assert '--preplace toolbox_B=12.6111,2.5958,0.455' in kv['isaac_args']
