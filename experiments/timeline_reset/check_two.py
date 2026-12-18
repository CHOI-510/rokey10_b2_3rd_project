"""CPU-only checks for the System V2 Timeline reset launch and handshake."""

import importlib
import os
from pathlib import Path
import runpy
import sys
from unittest.mock import Mock, patch

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/system_v2'))
cli = importlib.import_module('run')
distributed = importlib.import_module('demo_distributed')


@pytest.mark.parametrize('options,entry,vision', [
    (['--layout', 'two', '--host', 'gpu_a'], 'distributed', False),
    (['--layout', 'two', '--host', 'ops'], 'distributed', False),
    (['--layout', 'two', '--host', 'control'], 'distributed', False),
    (['--layout', 'three', '--host', 'gpu_a'], 'distributed', True),
    (['--layout', 'three', '--host', 'ops'], 'distributed', True),
    (['--layout', 'three', '--host', 'gpu_b'], 'exec', True),
    (['--layout', 'solo', '--demo'], 'solo', False),
    (['--layout', 'two', '--host', 'ops', '--db-path', '/tmp/operating.db'], 'exec', False),
    (['--layout', 'two', '--host', 'gpu_a', '--no-demo-timeline-reset'], 'exec', False),
    (['--layout', 'two', '--host', 'gpu_a', '--headless'], 'exec', False),
    (['--layout', 'two', '--host', 'gpu_b', '--demo-timeline-reset'], 'error', False),
    (['--layout', 'two', '--host', 'ops', '--db-path', '/tmp/operating.db',
      '--demo-timeline-reset'], 'error', False),
])
def test_cli(options, entry, vision):
    args = ['run.py', 'system', '--robots', '3', '--domain', '141',
            '--stock-validation', '--tray-profile', 'pocket', '--nav-profile', 'baseline']
    with patch.object(sys, 'argv', args + options), patch.dict(os.environ), \
            patch('overlay.verify'), patch.object(distributed, 'run') as run, \
            patch('demo_timeline.run') as solo, patch.object(cli.os, 'execvp') as execute:
        os.environ.pop('REPAIR_DEMO_VISION', None)
        if entry == 'error':
            with pytest.raises(SystemExit, match='2'):
                cli.main()
            execute.assert_not_called()
            run.assert_not_called()
            solo.assert_not_called()
            return
        cli.main()
        selected = {'distributed': run, 'solo': solo, 'exec': execute}[entry]
        selected.assert_called_once()
        argv = selected.call_args.args[1 if entry == 'exec' else 0]
        assert {'robots:=robot1,robot2,robot3', 'stock_validation:=true',
                'tray_profile:=pocket', 'nav_profile:=baseline'} <= set(argv)
        assert os.environ['ROS_DOMAIN_ID'] == '141'
        if entry == 'distributed':
            assert selected.call_args.kwargs == {'separate_vision': vision}
        else:
            assert (os.environ.get('REPAIR_DEMO_VISION') == '1') == vision


@pytest.mark.parametrize('layout', ['solo', 'two', 'three'])
def test_isaac_only_launch(layout, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setenv('REPAIR_DEMO_SESSION', '/tmp/mock-demo')
    monkeypatch.setenv('REPAIR_REPO', str(ROOT))
    launch = runpy.run_path(str(ROOT / 'repair_bringup/launch/up.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(
        layout=layout, host='gpu_a', robots='robot1,robot2,robot3',
        demo_isaac_only='true', demo_autoplay='true', stock_validation='true',
        isaac_args='--nav-camera-depth', tray_profile='pocket',
    )
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    actions = launch['setup'](context)
    assert len(actions) == 3  # Log, Isaac process, exit handler.
    command = ' '.join(context.perform_substitution(part)
                       for argument in actions[1].cmd for part in argument)
    for value in ('--play-on-start', '--stock-validation', '--nav-camera-depth', '--tray-profile pocket'):
        assert value in command


@pytest.mark.parametrize('separate_vision', [False, True])
def test_gpu_reset(tmp_path, separate_vision):
    link = Mock()
    def get(role):
        assert role == 'ops' or separate_vision
        epoch, phase = link.send.call_args.args
        return epoch, 'drained' if role == 'vision' else 'prepared'

    link.get.side_effect = get
    isaac, ros = Mock(), Mock()
    isaac.poll.return_value = ros.poll.return_value = None
    isaac.wait.return_value = 0

    def launch(argv, session, *extra):
        if session.name == '1':
            assert extra[-1] == 'demo_autoplay:=true'
            raise KeyboardInterrupt
        if extra[0] == 'demo_isaac_only:=true':
            assert extra[-1] == 'demo_autoplay:=false'
            (session / 'playing').touch()
            (session / 'restart').touch()
            return isaac
        (session / 'gpu_ready').touch()
        return ros

    def tick(_seconds):
        assert link.send.call_args.args[1] == 'running'
        (tmp_path / '0' / 'stopped').touch()

    with patch.object(distributed.time, 'sleep', side_effect=tick), \
            patch.object(distributed, '_launch', side_effect=launch), \
            patch.object(distributed, '_stop') as stop, patch.object(distributed, '_wait') as wait:
        with pytest.raises(KeyboardInterrupt):
            distributed._gpu([], tmp_path, link, Mock(), separate_vision=separate_vision)
    drained = {'vision': 'drained'} if separate_vision else {}
    assert [call.args[2] for call in wait.call_args_list] == [
        {'ops': 'prepared', **drained}, {'ops': 'closed', **drained}, {'ops': 'reset_done', **drained}]
    assert [call.args[1] for call in link.send.call_args_list] == [
        'waiting', 'starting', 'running', 'stopped', 'reset', 'waiting']
    stop.assert_any_call(ros)
    isaac.wait.assert_called_once_with(timeout=45)


@pytest.mark.parametrize('separate_vision', [False, True])
def test_ops_reset(tmp_path, separate_vision):
    phases = iter(['waiting', 'running', 'stopped'])
    link = Mock()

    def get(role):
        if role == 'vision':
            assert separate_vision
            return 'epoch', 'ready'
        return 'epoch', next(phases)

    link.get.side_effect = get
    ros = Mock()
    ros.poll.return_value = None

    def launch(argv, session, *extra):
        assert f'db_path:={tmp_path / "demo.db"}' in extra
        (session / 'ready').touch()
        return ros

    with patch.object(distributed, '_launch', side_effect=launch), \
            patch.object(distributed, '_stop') as stop, patch.object(distributed, '_wait') as wait, \
            patch.object(distributed, '_request_stop'), patch.object(distributed.time, 'sleep'), \
            patch.object(distributed.subprocess, 'run') as reset:
        def check_reset(*args, **kwargs):
            stop.assert_called_once_with(ros)
            assert (tmp_path / 'epoch' / 'stopped').exists()
            assert (tmp_path / 'epoch' / 'admit').exists()
            assert {'--all-processes-stopped', '--demo-inventory', str(tmp_path / 'demo.db')} <= set(args[0])

        reset.side_effect = check_reset
        with pytest.raises(StopIteration):
            distributed._ops([], ROOT, tmp_path, link, Mock(), Mock(), separate_vision=separate_vision)
    reset.assert_called_once()
    expected = {'gpu': 'reset'}
    if separate_vision:
        expected['vision'] = 'drained'
    wait.assert_called_once_with(link, 'epoch', expected)
    assert [call.args[1] for call in link.send.call_args_list] == ['prepared', 'ready', 'closed', 'reset_done']
