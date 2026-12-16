"""Dispatch System V2 commands to existing ROS and Isaac entry points."""
import argparse
import os
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]


def robot_list(count, parser):
    path = ROOT / 'repair_common/config/robots.yaml'
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    active = config['active']
    if not 1 <= count <= len(active):
        parser.error(f'--robots must be between 1 and {len(active)}')
    return ','.join(active[:count])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('sim', 'navigation', 'system'):
        sub = commands.add_parser(command)
        sub.add_argument('--robots', type=int)
        sub.add_argument('--domain', type=int, default=int(os.getenv('ROS_DOMAIN_ID', '136')))
    commands.choices['sim'].add_argument('--headless', action='store_true')
    system = commands.choices['system']
    system.add_argument('--host', choices=('gpu_a', 'gpu_b', 'ops', 'control'))
    system.add_argument('--layout', choices=('solo', 'two', 'three', 'three_nav', 'three_split'))
    system.add_argument('--fake', action='store_true')
    vision = commands.add_parser('vision')
    vision.add_argument('--role', required=True, choices=('manipulation', 'navigation', 'surveillance'))
    scenario = commands.add_parser('scenario')
    scenario.add_argument('scenario', choices=('toolbox_supply', 'retail_supply'))
    scenario.add_argument('--item', required=True)
    skill = commands.add_parser('skill')
    skill.add_argument('skill')
    skill.add_argument('--robot', default='robot1')
    skill.add_argument('--item')
    args = parser.parse_args()

    if hasattr(args, 'domain'):
        if not 0 <= args.domain <= 232:
            parser.error('ROS domain must be 0–232')
        os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    robots = robot_list(args.robots, parser) if getattr(args, 'robots', None) is not None else ''
    launch = ['ros2', 'launch', 'repair_bringup']
    if args.command == 'sim':
        argv = [str(ROOT / 'isaacpjt/repair_shop/run_isaac.sh'), '--wrist-camera']
        if robots:
            argv += ['--robots', robots]
        if args.headless:
            argv += ['--headless']
    elif args.command == 'navigation':
        argv = launch + ['pc_a.launch.py', f'robots:={robots}', 'fake_manip:=true', 'equipment:=false']
    elif args.command == 'system':
        layout = args.layout or ('two' if args.host else 'solo')
        host = 'ops' if args.host == 'control' else args.host or 'gpu_a'
        argv = launch + ['up.launch.py', f'layout:={layout}', f'host:={host}', f'robots:={robots}']
        if args.fake:
            argv += ['use_fake:=true', 'isaac:=false', 'gui:=false', 'web:=false']
    elif args.command == 'vision':
        if args.role != 'manipulation':
            parser.exit(2, f'{args.role}: MODEL MISSING\n')
        argv = launch + ['pc_c.launch.py']
    elif args.command == 'scenario':
        allowed = {'toolbox_supply': ('toolbox_A', 'toolbox_B'),
                   'retail_supply': ('bulb_box', 'engine_oil', 'washer_fluid')}
        if args.item not in allowed[args.scenario]:
            parser.error(f'{args.item}: invalid for {args.scenario}')
        argv = ['ros2', 'run', 'repair_control', 'cli', 'request', args.item]
    else:
        if args.skill != 'toolbox.front_scan':
            parser.exit(2, f'{args.skill}: independent execution is unavailable. Use the configured supply scenario.\n')
        item = args.item or 'toolbox_A'
        if item not in ('toolbox_A', 'toolbox_B'):
            parser.error('toolbox.front_scan requires toolbox_A or toolbox_B')
        from request_capture import run_capture
        return run_capture(args.robot, item)
    os.execvp(argv[0], argv)


if __name__ == '__main__':
    sys.exit(main())
