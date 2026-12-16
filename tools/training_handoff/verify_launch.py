#!/usr/bin/env python3
"""Check V2 wrapper and launch composition without starting any ROS or Isaac process."""

from pathlib import Path
import runpy
import sys
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.utilities import perform_substitutions

ROOT = Path(__file__).resolve().parents[2]


def actions(wrapper, up, *flags):
    with patch.object(sys, 'argv', ['run.py', 'system', '--domain', '141', *flags]), \
            patch('os.execvp') as execute, patch.dict('os.environ'):
        wrapper['main']()
        binary, argv = execute.call_args.args
        assert binary == 'ros2'
        assert argv[:4] == ['ros2', 'launch', 'repair_bringup', 'up.launch.py']
        options = dict(option.split(':=', 1) for option in argv[4:])
        context = LaunchContext()
        for declaration in up['generate_launch_description']().entities:
            if isinstance(declaration, DeclareLaunchArgument):
                context.launch_configurations[declaration.name] = perform_substitutions(
                    context, declaration.default_value)
        context.launch_configurations.update(options, wait_ready='false')
        with patch.dict(up['setup'].__globals__, _launch=lambda package, name, args: (package, name, args)):
            return up['setup'](context), context


def robots(entities):
    return [arguments for entry in entities if isinstance(entry, tuple)
            for _, name, arguments in [entry] if name == 'robot.launch.py']


def main():
    sys.path.insert(0, str(ROOT / 'tools/system_v2'))
    wrapper = runpy.run_path(str(ROOT / 'tools/system_v2/run.py'))
    up = runpy.run_path(str(ROOT / 'repair_bringup/launch/up.launch.py'))
    for count in range(1, 5):
        entities, ctx = actions(wrapper, up, '--robots', str(count))
        assert [row['ns'] for row in robots(entities)] == [f'robot{i}' for i in range(1, count + 1)]
        assert sum(isinstance(entry, ExecuteProcess) for entry in entities) == 1
        assert ctx.launch_configurations['sensor_odom'] == 'false'
        print(f'PASS {count} robot(s): namespace assignment and baseline Isaac startup plan')

    gpu, _ = actions(wrapper, up, '--layout', 'two', '--host', 'gpu_a', '--robots', '4')
    ops, _ = actions(wrapper, up, '--layout', 'two', '--host', 'ops', '--robots', '4')
    assert len(robots(gpu)) == 4 and not robots(ops)
    assert any(isinstance(action, tuple) and action[1] == 'pc_b.launch.py' for action in ops)
    assert not any(isinstance(action, tuple) and action[1] == 'pc_b.launch.py' for action in gpu)
    print('PASS distributed launch assigns control only to ops and four namespaces only to GPU A')

    nav = ROOT / 'robotics/repair_navigation/params'
    sensor = ROOT / 'isaacpjt/repair_shop/config/robot1_sensor_input_lidar_icp.yaml'
    entities, _ = actions(wrapper, up, '--robots', '1', '--sensor-config', str(sensor),
                          '--wheel-kinematics-file', str(nav / 'robot1_wheel_kinematics_lidar_icp.yaml'),
                          '--scan-refine', '--terminal-recovery', '--forward-vision', '--vision-slowdown')
    row, = robots(entities)
    for key in ('sensor_odom', 'scan_refine', 'terminal_recovery', 'forward_vision', 'vision_slowdown'):
        assert row[key] == 'true'
    print('PASS sensor and RGB-D flags forwarded to robot1')


if __name__ == '__main__':
    main()
