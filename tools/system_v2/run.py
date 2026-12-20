"""Dispatch System V2 commands to existing ROS and Isaac entry points."""
import argparse
import os
import shlex
from pathlib import Path
import sys
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[2]


def robot_list(count, parser):
    path = ROOT / 'repair_common/config/robots.yaml'
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    active = config['active']
    if count is None:
        return ','.join(active)
    available = [*active, *(name for name in config['robots'] if name not in active)]
    if not 1 <= count <= len(available):
        parser.error(f'--robots must be between 1 and {len(available)}')
    return ','.join(available[:count])


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog='Additional commands: check, build (handled by run.sh)')
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('sim', 'navigation', 'system'):
        sub = commands.add_parser(command)
        sub.add_argument('--robots', type=int)
        sub.add_argument('--domain', type=int, default=int(os.getenv('ROS_DOMAIN_ID', '136')))
        sub.add_argument('--sensor-odom', action=argparse.BooleanOptionalAction, default=None,
                         help='Use wheel/IMU odometry (default for real bringup)')
    for command in ('sim', 'system'):
        sub = commands.choices[command]
        sub.add_argument('--headless', action='store_true')
        sub.add_argument('--nav-camera', action='store_true', help='Publish front D455 RGB')
        sub.add_argument('--nav-camera-depth', action='store_true', help='Publish front D455 RGB-D, calibration and TF')
        sub.add_argument('--worker-walk', action=argparse.BooleanOptionalAction, default=None,
                         help='Enable the Worker1 walking routine in Isaac')
        sub.add_argument('--sensor-config', type=Path, help='Existing Isaac sensor calibration YAML')
        sub.add_argument('--render-every', type=int, default=1, metavar='N',
                         help='Render one of every N physics steps in Isaac (default: 1)')
        sub.add_argument('--video-recorder', action='store_true',
                         help='Enable offscreen aligned top-view + wall-safe follow-cam recording')
        sub.add_argument('--timing-profile', choices=('realtime', 'gui_60hz'),
                         help='Central timing.yaml profile (defaults to gui_60hz for live simulation)')
    system = commands.choices['system']
    system.add_argument('--robot', choices=('robot1', 'robot2', 'robot3'),
                        help='Select one robot for individual system validation')
    system.add_argument('--wheel-kinematics-file', type=Path, help='Existing ROS wheel calibration YAML')
    system.add_argument('--wheel-kinematics-dir', type=Path, help='Verified <robot>.yaml wheel calibrations')
    system.add_argument('--lidar-icp', action='store_true')
    system.add_argument('--scan-refine', action='store_true')
    system.add_argument('--terminal-recovery', action='store_true')
    system.add_argument('--nav2-params-file', type=Path, help='Verified Nav2 YAML (replaces nav-profile)')
    system.add_argument('--move-to-params-file', type=Path, help='Verified MoveTo ROS parameter YAML')
    system.add_argument('--isolated-local-escape', action='store_true')
    system.add_argument('--isolated-escape-body-bounds', help='Measured stowed footprint as [xmin,ymin,xmax,ymax] in m')
    system.add_argument('--forward-vision', action=argparse.BooleanOptionalAction, default=None)
    system.add_argument('--no-cctv', action='store_true', help='Disable surveillance cameras for sensor-only validation')
    system.add_argument('--vision-slowdown', action='store_true')
    system.add_argument('--nav-vision-weights', type=Path, help='Local YOLO11n weights on the navigation host')
    system.add_argument('--stock-box-weights', type=Path, help='Local S/L stock segmentation model on the vision host')
    standalone = commands.add_parser('standalone')
    standalone.add_argument('--plan', type=Path, required=True)
    standalone.add_argument('--tray-profile', choices=('pocket',), default='pocket')
    standalone.add_argument('--domain', type=int, required=True)
    standalone.add_argument('--headless', action='store_true')
    standalone.add_argument('--live', action='store_true')
    commands.choices['sim'].add_argument('--tray-profile', choices=('pocket',))
    commands.choices['sim'].add_argument('--retail-tray-demo', action='store_true')
    commands.choices['navigation'].add_argument('--nav-profile', choices=('baseline', 'anticipatory'), default='baseline')
    system.add_argument('--nav-profile', choices=('baseline', 'anticipatory', 'validated_forward'), default='baseline')
    system.add_argument('--tray-profile', choices=('pocket',), default='pocket')
    system.add_argument('--host', choices=('gpu_a', 'gpu_b', 'ops', 'control'))
    system.add_argument('--layout', choices=('solo', 'two', 'three', 'three_nav', 'three_split'))
    system.add_argument('--fake', action='store_true')
    system.add_argument('--db-path', type=Path)
    system.add_argument('--demo', action='store_true', help='Run the isolated simulation demo profile')
    system.add_argument('--demo-timeline-reset', action=argparse.BooleanOptionalAction, default=None,
                        help='Cold restart on Timeline Stop → Play (default on with --demo or supported two/three-host system)')
    system.add_argument('--apply-demo-inventory', action='store_true')
    system.add_argument('--stock-validation', action='store_true')
    system.add_argument('--gui', action=argparse.BooleanOptionalAction, default=None)
    system.add_argument('--web', action=argparse.BooleanOptionalAction, default=None)
    system.add_argument('--play-on-start', action=argparse.BooleanOptionalAction, default=None)
    system.add_argument('--toolbox-direct-approach', action='store_true')
    system.add_argument('--cooperative-transport', action='store_true')
    system.add_argument('--toolbox-slots', action='store_true', help='Use slot-aware toolbox integration')
    system.add_argument('--toolbox-supply-only', action='store_true')
    system.add_argument('--toolbox-batch-cleanup', action='store_true')
    vision = commands.add_parser('vision')
    vision.add_argument('--role', required=True, choices=('manipulation', 'navigation', 'surveillance'))
    vision.add_argument('--robot', default='robot1', help='Robot namespace for the navigation detector')
    vision.add_argument('--weights', type=Path, help='Model weights for the navigation detector')
    scenario = commands.add_parser('scenario')
    scenario.add_argument('scenario', choices=('toolbox_supply', 'retail_supply', 'stock_supply'))
    scenario.add_argument('--item', required=True)
    scenario.add_argument('--workplace')
    scenario.add_argument('--robot')
    skill = commands.add_parser('skill')
    skill.add_argument('skill')
    skill.add_argument('--robot', default='robot1')
    skill.add_argument('--item')
    args = parser.parse_args()

    selected_robot = getattr(args, 'robot', None) if args.command == 'system' else None

    if selected_robot and args.robots not in (None, 1):
        parser.error('--robot requires a single robot')
    if args.command == 'system':
        if args.demo and (args.db_path is not None or args.apply_demo_inventory):
            parser.error('--demo uses a private YAML-seeded DB')
        allowed = {'solo': (None, 'gpu_a'), 'two': ('gpu_a', 'ops', 'control'),
                   'three': ('gpu_a', 'gpu_b', 'ops', 'control')}
        if args.demo_timeline_reset is None:
            args.demo_timeline_reset = args.demo or (
                args.layout in ('two', 'three') and args.host in allowed[args.layout]
                and not args.fake and not args.headless
                and args.db_path is None and not args.apply_demo_inventory)
        if args.demo_timeline_reset:
            args.layout = args.layout or 'solo'
            if (args.fake or args.host not in allowed.get(args.layout, ())
                    or (args.headless and args.host in (None, 'gpu_a'))
                    or args.db_path is not None or args.apply_demo_inventory):
                parser.error('Timeline reset requires a graphical GPU, solo, two or three layout, and a private YAML-seeded DB')

    validated_forward = args.command == 'system' and args.nav_profile == 'validated_forward'
    if validated_forward:
        if args.robots not in (None, 1) or args.fake or args.sensor_odom is False:
            parser.error('validated_forward requires real single-robot simulation')
        if selected_robot == 'robot3':
            parser.error('robot3 requires verified suction footprint before validated_forward')
        if any((args.sensor_config, args.wheel_kinematics_file, args.wheel_kinematics_dir, args.nav2_params_file,
                args.move_to_params_file, args.isolated_escape_body_bounds)):
            parser.error('validated_forward uses the original validated navigation and sensor settings')
        args.nav_profile = 'baseline'  # The explicit Nav2 file replaces the launch profile.
        args.sensor_config = ROOT / 'isaacpjt/repair_shop/config' / (
            'operational_sensor_input.yaml' if selected_robot == 'robot2'
            else 'robot1_sensor_input_initial.yaml')
        params = ROOT / 'robotics/repair_navigation/params'
        args.wheel_kinematics_file = params / 'robot1_wheel_kinematics_lidar_icp.yaml'
        args.nav2_params_file = params / 'nav2_validated_forward.yaml'
        args.move_to_params_file = (
            params / 'multi_robot/robot2_move_to.yaml'
            if selected_robot == 'robot2'
            else ROOT / 'tools/experiment/local_escape/final_20261216/move_to.yaml'
        )
        args.isolated_escape_body_bounds = '[-0.46625378727912903, -0.3965823450766484, 0.46625378727912903, 0.39658234593505254]'
        args.nav_vision_weights = args.nav_vision_weights or Path.home() / 'robot_models/navigation/yolo11n.pt'
        if not args.nav_vision_weights.is_file():
            parser.error(f'navigation weights missing: {args.nav_vision_weights}')
        args.lidar_icp = args.scan_refine = args.terminal_recovery = args.isolated_local_escape = True
        args.forward_vision = args.vision_slowdown = args.nav_camera_depth = True
        args.play_on_start = args.no_cctv = True

    if args.command == 'system':
        sensor = not args.fake if args.sensor_odom is None else args.sensor_odom
        if args.wheel_kinematics_file and args.wheel_kinematics_dir:
            parser.error('select one wheel calibration override')
        if (args.fake and sensor) or (not sensor and any((
                args.sensor_config, args.wheel_kinematics_file, args.wheel_kinematics_dir,
                args.lidar_icp, args.terminal_recovery, args.isolated_local_escape))):
            parser.error('sensor calibration, ICP and recovery require real sensor navigation')
    elif args.command == 'sim':
        sensor = not args.retail_tray_demo if args.sensor_odom is None else args.sensor_odom
        if (sensor and args.retail_tray_demo) or (args.sensor_config and not sensor):
            parser.error('Isaac sensor calibration requires sensor mode outside the standalone retail demo')
        if sensor and args.robots == 4 and not args.sensor_config:
            parser.error('robot4 requires an explicit Isaac sensor calibration')
    for name in ('sensor_config', 'wheel_kinematics_file'):
        path = getattr(args, name, None)
        if path is not None and not path.is_file():
            parser.error(f'calibration file missing: {path}')

    if args.command == 'system':
        if args.wheel_kinematics_dir and not args.wheel_kinematics_dir.is_dir():
            parser.error(f'wheel calibration directory missing: {args.wheel_kinematics_dir}')
        for path in (args.nav2_params_file, args.move_to_params_file):
            if path is not None and not path.is_file():
                parser.error(f'parameter file missing: {path}')

    if args.command == 'system' or (args.command == 'standalone' and args.live):
        from overlay import verify

        try:
            verify(ROOT)
        except (LookupError, RuntimeError) as exc:
            parser.exit(2, f'Overlay error: {exc}\n')
    if hasattr(args, 'domain'):
        if not 0 <= args.domain <= 232:
            parser.error('ROS domain must be 0–232')
        os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    count = getattr(args, 'robots', None)
    if selected_robot:
        robots = selected_robot
    elif validated_forward:
        robots = 'robot1'
    else:
        robots = robot_list(count, parser) if count is not None or args.command in ('sim', 'system') else ''
    isaac_args = []
    if getattr(args, 'render_every', 1) < 1:
        parser.error('--render-every must be at least 1')
    if getattr(args, 'render_every', 1) > 1:
        isaac_args += ['--render-every', str(args.render_every)]
    if getattr(args, 'timing_profile', None):
        os.environ['REPAIR_TIMING_PROFILE'] = args.timing_profile
    elif args.command == 'sim' or (args.command == 'system' and not getattr(args, 'fake', False)):
        os.environ.setdefault('REPAIR_TIMING_PROFILE', 'gui_60hz')
    if (args.command == 'vision' or (args.command == 'system' and not getattr(args, 'fake', False))):
        default_vision_py = Path.home() / '3rd_project_ws/envs/seg13/bin/python'
        if 'REPAIR_VISION_PYTHON' not in os.environ and default_vision_py.is_file():
            os.environ['REPAIR_VISION_PYTHON'] = str(default_vision_py)
        weights_dir = Path.home() / 'Downloads/shop_sets_weights_v2'
        tb_w = weights_dir / 'toolbox_AB_seg_v2_best.pt'
        rt_w = weights_dir / 'retail_3cls_seg_v2_best.pt'
        if 'REPAIR_TOOLBOX_WEIGHTS' not in os.environ and tb_w.is_file():
            os.environ['REPAIR_TOOLBOX_WEIGHTS'] = str(tb_w)
        if 'REPAIR_RETAIL_WEIGHTS' not in os.environ and rt_w.is_file():
            os.environ['REPAIR_RETAIL_WEIGHTS'] = str(rt_w)
        if 'SEG13_DEVICE' not in os.environ and Path('/dev/nvidia0').exists():
            os.environ['SEG13_DEVICE'] = 'cuda:0'
    if getattr(args, 'headless', False):
        isaac_args.append('--headless')
    if getattr(args, 'video_recorder', False):
        isaac_args.append('--video-recorder')
    play = getattr(args, 'play_on_start', None)
    if args.command != 'system' and (play is True or (play is None and getattr(args, 'headless', False))):
        isaac_args.append('--play-on-start')
    if args.command == 'sim' and sensor:
        sensor_config = args.sensor_config or ROOT / 'isaacpjt/repair_shop/config/operational_sensor_input.yaml'
        isaac_args += ['--sensor-odom', '--physics-lidar', '--sensor-config', str(sensor_config.resolve())]
    if getattr(args, 'nav_camera_depth', False) or (args.command == 'sim' and sensor):
        isaac_args.append('--nav-camera-depth')
    elif getattr(args, 'nav_camera', False):
        isaac_args.append('--nav-camera')
    worker_walk = getattr(args, 'worker_walk', None)
    if worker_walk is not None:
        isaac_args.append('--worker-walk' if worker_walk else '--no-worker-walk')
    launch = ['ros2', 'launch', 'repair_bringup']
    if args.command == 'standalone':
        argv = [str(ROOT / 'isaacpjt/repair_shop/run_isaac.sh'), '--robots', 'robot1',
                '--tray-profile', args.tray_profile, '--skill-plan', str(args.plan.resolve())]
        if args.headless:
            argv += ['--headless']
        if args.live:
            from live_detection import run
            return run(argv, args.plan.resolve(), ROOT)
    elif args.command == 'sim':
        argv = [str(ROOT / 'isaacpjt/repair_shop/run_isaac.sh'), '--wrist-camera']
        if args.retail_tray_demo:
            if args.robots not in (None, 1):
                parser.error('--retail-tray-demo requires one robot')
            robots = 'robot1'
            argv.append('--retail-tray-demo')
        if robots:
            argv += ['--robots', robots]
        if args.tray_profile:
            argv += ['--tray-profile', args.tray_profile]
        argv += isaac_args
    elif args.command == 'navigation':
        argv = launch + ['pc_a.launch.py', f'robots:={robots}', 'fake_manip:=true', 'equipment:=false', f'nav_profile:={args.nav_profile}']
        if args.sensor_odom is not None:
            argv.append(f'sensor_odom:={str(args.sensor_odom).lower()}')
    elif args.command == 'system':
        layout = args.layout or ('two' if args.host else 'solo')
        host = 'ops' if args.host == 'control' else args.host or 'gpu_a'
        argv = launch + ['up.launch.py', f'layout:={layout}', f'host:={host}', f'robots:={robots}', f'nav_profile:={args.nav_profile}']
        argv += [f'tray_profile:={args.tray_profile}']
        if args.no_cctv:
            isaac_args.append('--no-cctv')
        if isaac_args:
            argv += [f'isaac_args:={shlex.join(isaac_args)}']
        if args.sensor_odom is not None:
            argv.append(f'sensor_odom:={str(args.sensor_odom).lower()}')
        if args.play_on_start is not None:
            argv.append(f'play_on_start:={str(args.play_on_start).lower()}')
        for name in ('sensor_config', 'wheel_kinematics_dir', 'wheel_kinematics_file'):
            if path := getattr(args, name):
                argv.append(f'{name}:={path.resolve()}')
        if args.lidar_icp:
            argv += ['lidar_icp:=true']
        for name in ('nav2_params_file', 'move_to_params_file'):
            if path := getattr(args, name):
                argv.append(f'{name}:={path.resolve()}')
        for flag in ('scan_refine', 'terminal_recovery', 'isolated_local_escape', 'vision_slowdown'):
            if getattr(args, flag):
                argv.append(f'{flag}:=true')
        if args.forward_vision is not None:
            argv.append(f'forward_vision:={str(args.forward_vision).lower()}')
        if args.isolated_escape_body_bounds:
            argv.append(f'isolated_escape_body_bounds:={args.isolated_escape_body_bounds}')
        if args.nav_vision_weights:
            argv.append(f'nav_vision_weights:={args.nav_vision_weights.resolve()}')
        if args.stock_box_weights:
            if not args.stock_box_weights.is_file():
                parser.error(f'stock box weights missing: {args.stock_box_weights}')
            argv.append(f'stock_box_weights:={args.stock_box_weights.resolve()}')
        if args.toolbox_slots:
            if args.toolbox_batch_cleanup:
                parser.error('--toolbox-slots requires the per-slot return path')
            argv.append('capabilities_profile:=' + ('fake_slots' if args.fake else 'isaac_slots'))
        if args.toolbox_direct_approach:
            if args.fake:
                parser.error('--toolbox-direct-approach requires the real Pocket simulation')
            argv += ['toolbox_direct_approach:=true']
        if args.cooperative_transport:
            argv += ['cooperative_transport:=true']
        if args.toolbox_batch_cleanup:
            argv.append('toolbox_batch_cleanup:=true')
        if args.toolbox_supply_only:
            argv += ['toolbox_supply_only:=true']
        if args.demo and not args.demo_timeline_reset and host in ('gpu_a', 'ops'):
            args.db_path = Path(tempfile.mkdtemp(prefix='repair-demo-manual-')) / 'demo.db'
        if args.db_path is not None:
            argv.append(f'db_path:={args.db_path.expanduser().resolve()}')
        if args.stock_validation:
            argv.append('stock_validation:=true')
        if args.apply_demo_inventory or (args.demo and not args.demo_timeline_reset):
            argv.append('apply_demo_inventory:=true')
        if args.fake:
            argv += ['use_fake:=true', 'isaac:=false']
        for name in ('gui', 'web'):
            enabled = getattr(args, name)
            if enabled is None and args.fake:
                enabled = False
            if enabled is not None:
                argv.append(f'{name}:={str(enabled).lower()}')
    elif args.command == 'vision':
        if args.role == 'manipulation':
            argv = launch + ['pc_c.launch.py']
        elif args.role == 'navigation':
            from repair_common.config_loader import ConfigLoader, load_robots
            from repair_common import names

            if args.robot not in load_robots()['robots']:
                parser.error(f'unknown robot: {args.robot}')
            stream = ConfigLoader().load('vision/streams.yaml')['navigation']
            model_path = args.weights or os.getenv(stream['model_env'])
            if model_path and not Path(model_path).is_file():
                parser.error(f'navigation weights missing: {model_path}')
            argv = ['ros2', 'run', 'repair_navigation_vision', 'nav_camera_detector', '--ros-args',
                    '-p', 'use_sim_time:=true', '-p', f'robot_namespace:={args.robot}',
                    '-p', f'rgb_topic:={names.ns(args.robot, names.NAV_CAM_RGB)}',
                    '-p', 'camera_reliable:=false', '-p', 'confidence:=0.35', '-p', 'cpu_threads:=2']
            if model_path:
                argv += ['-p', f'model_path:={Path(model_path).resolve()}']
        else:
            argv = ['ros2', 'run', 'repair_vision', f'{args.role}_vision']
    elif args.command == 'scenario':
        allowed = {'toolbox_supply': ('toolbox_A', 'toolbox_B'),
                   'retail_supply': ('bulb_box', 'engine_oil', 'washer_fluid'),
                   'stock_supply': ('stock_box_s', 'stock_box_l')}
        if args.item not in allowed[args.scenario]:
            parser.error(f'{args.item}: invalid for {args.scenario}')
        argv = ['ros2', 'run', 'repair_control', 'cli', 'request', args.item]
        if args.workplace:
            argv += ['--workplace', args.workplace]
        if args.robot:
            argv += ['--robots', args.robot]
    else:
        if args.skill == 'retail.oil_grasp':
            if args.item and args.item != 'engine_oil':
                parser.error('retail.oil_grasp requires engine_oil')
            item = 'engine_oil'
        elif args.skill in ('toolbox.front_scan', 'toolbox.grasp'):
            item = args.item or 'toolbox_A'
            if item not in ('toolbox_A', 'toolbox_B'):
                parser.error(f'{args.skill} requires toolbox_A or toolbox_B')
        else:
            parser.exit(2, f'{args.skill}: independent execution is unavailable.\n')
        robots_cfg = ROOT / 'repair_common/config/robots.yaml'
        if args.robot not in yaml.safe_load(robots_cfg.read_text(encoding='utf-8'))['robots']:
            parser.error(f'unknown robot: {args.robot}')
        from request_capture import run_capture
        return run_capture(args.robot, item, pick=args.skill != 'toolbox.front_scan')
    if getattr(args, 'demo_timeline_reset', False):
        if args.layout in ('two', 'three'):
            if host != 'gpu_b':
                from demo_distributed import run
                return run(argv, ROOT, host, separate_vision=args.layout == 'three')
            os.environ['REPAIR_DEMO_VISION'] = '1'
        else:
            from demo_timeline import run
            return run(argv, ROOT)
    try:
        os.execvp(argv[0], argv)
    except OSError as exc:
        parser.exit(1, f"{argv[0]}: {exc.strerror}\n")


if __name__ == '__main__':
    sys.exit(main())
