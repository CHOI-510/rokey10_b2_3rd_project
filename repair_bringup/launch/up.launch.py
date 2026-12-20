"""PC 한 대 = 터미널 하나 · deploy.yaml 배치대로 이 PC 의 역할만 켠다.

  ros2 launch repair_bringup up.launch.py                          # 기본 배치(two) · host 는 IP 로 자동
  ros2 launch repair_bringup up.launch.py layout:=three host:=gpu_b # 비전 전용 GPU 노트북
  ros2 launch repair_bringup up.launch.py layout:=solo use_fake:=true isaac:=false   # 노트북 한 대 fake

순서: sim 역할이면 Isaac(run_isaac.sh)을 같이 띄운다 → wait_ready 가 /clock · 이 PC 로봇의 scan 을 확인 →
그때 Nav2 · 팔 서버 · 비전을 켠다 (다른 PC 의 Isaac 을 기다리는 것도 같은 게이트). 관제는 바로 뜬다.
use_fake:=true 면 Isaac 없이 게이트도 건너뛴다. 배치 · 역할 설명은 repair_common/config/deploy.yaml.
"""
import json
import os
import shlex
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import Action, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from repair_common import deploy
from repair_common.config_loader import _config_dir, load_robots

PASS_NAV = ('scan_refine', 'terminal_recovery', 'nav2_params_file', 'move_to_params_file',
            'lidar_icp', 'manip_task', 'require_sim_mode', 'nav_profile',
            'isolated_local_escape', 'isolated_escape_body_bounds',
            'nav_vision_weights')


def _repo_root():
    env = os.environ.get('REPAIR_REPO')
    if env:
        return Path(env)
    # colcon --symlink-install: share/repair_common/config → 소스의 repair_common/config
    return Path(os.path.realpath(Path(_config_dir()) / 'deploy.yaml')).parents[2]


def _launch(pkg, name, args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments={k: str(v) for k, v in args.items()}.items())


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return arg(name).lower() == 'true'

    cfg = deploy.load()
    layout = arg('layout') or cfg.get('default_layout', 'two')
    robots = [r.strip() for r in arg('robots').split(',') if r.strip()] or list(load_robots().get('active') or [])
    fake = on('use_fake')
    stock_validation = on('stock_validation')
    if stock_validation and (fake or on('real_mode')):
        raise RuntimeError('stock_validation requires the Isaac simulation backend')
    sensor_odom = (arg('sensor_odom') or str(not fake)).lower() == 'true'
    if on('isolated_local_escape') and (not robots or any(r not in ('robot1', 'robot2', 'robot3') for r in robots) or not sensor_odom):
        raise RuntimeError('isolated_local_escape requires robot1, robot2 or robot3 with sensor_odom:=true')
    forward_vision = (arg('forward_vision') or str(not fake)).lower() == 'true'
    vision_slowdown = (arg('vision_slowdown') or str(forward_vision)).lower() == 'true'
    if vision_slowdown and not forward_vision:
        raise RuntimeError('vision_slowdown requires forward_vision')
    if fake and (sensor_odom or forward_vision):
        raise RuntimeError('sensor_odom and forward_vision require real navigation')
    host = arg('host') or deploy.guess_host(layout, cfg)
    if not host:
        raise RuntimeError(f'host:= 를 지정하세요 · {layout} 배치의 PC: {", ".join(cfg["layouts"][layout])} '
                           '(deploy.yaml hosts 의 IP 와 이 PC 주소가 안 맞음)')
    p = deploy.plan(layout, host, robots, cfg)
    roles, mine = p['roles'], p['robots']
    wheel_files = {}
    if sensor_odom:
        wheel_dir = arg('wheel_kinematics_dir')
        wheel_override = arg('wheel_kinematics_file')
        if wheel_dir and wheel_override:
            raise RuntimeError('Specify either wheel_kinematics_dir or wheel_kinematics_file')
        default_robots = {'robot1', 'robot2', 'robot3'}
        if set(robots) - default_robots and (not arg('sensor_config') or not (wheel_dir or wheel_override)):
            raise RuntimeError('Robots outside the operational fleet require explicit sensor and wheel calibration')
        sensor_config = str(Path(arg('sensor_config') or (
            _repo_root() / 'isaacpjt/repair_shop/config/operational_sensor_input.yaml')).expanduser().resolve())
        if 'sim' in roles and on('isaac'):
            with open(sensor_config, encoding='utf-8') as stream:
                sensors = yaml.safe_load(stream)
            missing = set(robots) - sensors.keys() if isinstance(sensors, dict) else set(robots)
            if missing:
                raise RuntimeError(f'Missing verified Isaac sensor configuration for {sorted(missing)}')
        if 'nav' in roles:
            for rid in mine:
                if wheel_dir:
                    wheel_file = Path(wheel_dir).expanduser() / f'{rid}.yaml'
                elif wheel_override:
                    wheel_file = Path(wheel_override).expanduser()
                else:
                    wheel_file = (Path(get_package_share_directory('repair_navigation')) / 'params'
                                  / 'robot1_wheel_kinematics_lidar_icp.yaml')
                if not wheel_file.is_file():
                    raise RuntimeError(f'Missing wheel calibration file for {rid}: {wheel_file}')
                wheel_files[rid] = str(wheel_file.resolve())

    capabilities_profile = arg('capabilities_profile') or ('fake' if fake else 'real')
    if capabilities_profile.startswith('fake') != fake:
        raise RuntimeError('capabilities_profile and use_fake must select the same backend')
    out = [LogInfo(msg=f'[up] 배치 {layout} · 이 PC {host} · 역할 {roles} · 주행/팔 로봇 {mine or "-"} · '
                       f'전체 로봇 {robots} · ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "(없음)")}'
                       + (' · fake' if fake else ''))]

    demo = bool(os.environ.get('REPAIR_DEMO_SESSION'))
    isaac_only = on('demo_isaac_only')
    if isaac_only and (not demo or layout not in ('solo', 'two', 'three') or fake or 'sim' not in roles or not on('isaac')):
        raise RuntimeError('Invalid demo Isaac launch')
    control = []

    # ── 1단계: 바로 켜는 것 (Isaac · 장비 · 관제)
    if 'sim' in roles:
        if on('isaac') and not fake:
            script = _repo_root() / 'isaacpjt/repair_shop/run_isaac.sh'
            if not script.exists():
                raise RuntimeError(f'run_isaac.sh 없음: {script} (REPAIR_REPO=<repo> 로 지정)')
            isaac_args = shlex.split(arg('isaac_args'))
            if any(x.split('=')[0] in ('--robots', '--sensor-odom', '--sensor-config', '--stock-validation') for x in isaac_args):
                raise RuntimeError('Use robots:= and sensor_odom:= in up.launch.py')
            if any(x.split('=')[0] == '--scene-usd' for x in isaac_args):
                raise RuntimeError('Operational launch requires the Common scene matched to the Nav2 map')
            if robots:
                spawned_robots = list(robots)
                if 'robot1' not in spawned_robots and any(
                        r in ('robot2', 'robot3') for r in spawned_robots):
                    spawned_robots.insert(0, 'robot1')
                isaac_args += ['--robots', ','.join(spawned_robots)]
                if spawned_robots != robots:
                    isaac_args += ['--navigation-robots', ','.join(robots)]
            if arg('tray_profile'):
                if any(x.split('=')[0] == '--tray-profile' for x in isaac_args):
                    raise RuntimeError('Specify the tray profile using tray_profile:=')
                isaac_args += ['--tray-profile', arg('tray_profile')]
            if stock_validation:
                isaac_args += ['--stock-validation']
            if not isaac_only and on('play_on_start') and '--play-on-start' not in isaac_args:
                isaac_args += ['--play-on-start']
            if sensor_odom:
                isaac_args += ['--sensor-odom', '--sensor-config', sensor_config]
                if '--physics-lidar' not in isaac_args:
                    isaac_args += ['--physics-lidar']
            rgb = '--nav-camera'
            rgbd = '--nav-camera-depth'
            if rgbd in isaac_args or vision_slowdown:
                isaac_args = [x for x in isaac_args if x not in (rgb, rgbd)] + [rgbd]
            elif rgb in isaac_args or forward_vision:
                isaac_args = [x for x in isaac_args if x != rgb] + [rgb]
            if isaac_only and on('demo_autoplay') and '--play-on-start' not in isaac_args:
                isaac_args.append('--play-on-start')
            sim = ExecuteProcess(cmd=['bash', str(script), *isaac_args], name='isaac', output='screen')
            out.append(sim)
            if isaac_only:
                return out + [RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[Shutdown()]))]
        out.append(_launch('repair_equipment', 'fake_equipment.launch.py',
                           {'real': '' if fake else 'lift_1,lift_2,car_1,car_2'}))
        if on('cooperative_transport'):
            out.append(Node(package='repair_control', executable='fake_cooperative_executor', output='screen') if fake
                       else Node(package='repair_manipulator', executable='cooperative_bridge_server', output='screen'))
    if 'control' in roles:
        common = {'gui': arg('gui'), 'web': arg('web'), 'db_path': arg('db_path'),
                  'cooperative_transport': arg('cooperative_transport'), 'real_mode': arg('real_mode')}
        control.append(_launch('repair_bringup', 'pc_b.launch.py',
                           {**common, 'robots': ','.join(robots), 'web_port': arg('web_port'),
                            'toolbox_direct_approach': arg('toolbox_direct_approach'),
                            'toolbox_supply_only': arg('toolbox_supply_only'),
                            'toolbox_batch_cleanup': arg('toolbox_batch_cleanup'),
                            'toolbox_staged': str(arg('tray_profile') == 'pocket').lower(),
                            'capabilities_profile': capabilities_profile,
                            'stock_validation': arg('stock_validation'),
                            'runtime_preflight': arg('runtime_preflight'),
                            'apply_demo_inventory': arg('apply_demo_inventory')}))

    if not demo:
        out.extend(control)

    # ── 2단계: Isaac 이 돌기 시작한 뒤 (주행 · 팔 · 비전)
    later = []
    nav, arm = 'nav' in roles, 'arm' in roles
    ey_arg = arg('encounter_yield').lower()
    encounter_on = (ey_arg == 'true') or (ey_arg == '' and not fake and len(robots) >= 2)
    if encounter_on and (fake or len(robots) < 2):
        raise RuntimeError('encounter_yield requires real navigation with 2 or more robots')
    if (nav or arm) and mine:
        esc_arg = arg('isolated_local_escape').lower()
        for idx, rid in enumerate(mine):
            la = {'ns': rid, 'nav': str(nav).lower(), 'manip': str(arm).lower(), 'use_fake': arg('use_fake')}
            la.update({k: arg(k) for k in PASS_NAV})
            if rid == 'robot3':
                esc_on = False
            elif esc_arg in ('true', 'false'):
                esc_on = esc_arg == 'true'
            else:
                esc_on = bool(nav and sensor_odom and encounter_on and rid in ('robot1', 'robot2'))
            la['isolated_local_escape'] = str(esc_on).lower()
            if esc_on and not la.get('isolated_escape_body_bounds'):
                nav_share_r = Path(get_package_share_directory('repair_navigation'))
                m_yaml = nav_share_r / f'params/multi_robot/{rid}_move_to.yaml'
                if m_yaml.is_file():
                    m_doc = yaml.safe_load(m_yaml.read_text(encoding='utf-8')) or {}
                    m_bounds = ((m_doc.get(f'/{rid}/move_to_server') or {}).get('ros__parameters') or {}).get(
                        'isolated_escape_body_bounds')
                    if m_bounds:
                        la['isolated_escape_body_bounds'] = json.dumps(m_bounds)
            la.update(sensor_odom=str(nav and sensor_odom).lower(),
                      forward_vision=str(nav and forward_vision).lower(),
                      vision_slowdown=str(nav and vision_slowdown).lower(),
                      encounter_yield=str(nav and encounter_on).lower())
            if nav and sensor_odom:
                la['wheel_kinematics_file'] = wheel_files[rid]
            la['toolbox_slot_execution'] = str(capabilities_profile == 'isaac_slots').lower()
            la['toolbox_seed'] = str(arg('tray_profile') == 'pocket').lower()
            robot_action = _launch('repair_bringup', 'robot.launch.py', la)
            if not fake and nav and idx > 0 and isinstance(robot_action, Action):
                robot_action = TimerAction(period=2.5 * idx, actions=[robot_action])
            later.append(robot_action)
    if nav and encounter_on:
        verified = arg('encounter_safety_verified').lower() != 'false'
        if not verified:
            raise RuntimeError('encounter_yield requires verified collision protection')
        nav_share = Path(get_package_share_directory('repair_navigation'))
        override = arg('nav2_params_file')
        profile = arg('nav_profile')
        default_params = 'nav2_validated_forward.yaml' if profile == 'baseline' else 'nav2_params.yaml'
        params_path = Path(override) if override else (nav_share / 'params' / default_params)
        params = yaml.safe_load(params_path.read_text(encoding='utf-8'))
        monitor = params['collision_monitor']['ros__parameters']
        if not monitor['Stop']['enabled'] or not monitor['scan']['enabled'] or monitor['source_timeout'] <= 0:
            raise RuntimeError('Collision Monitor 정지 및 센서 단절 보호를 먼저 복구해야 합니다.')
        local = params['local_costmap']['local_costmap']['ros__parameters']
        footprint = yaml.safe_load(local['footprint'])
        base_hl = max(abs(x) for x, _ in footprint)
        base_hw = max(abs(y) for _, y in footprint)
        footprints = {rid: [base_hl, base_hw] for rid in robots}
        if 'robot3' in robots:
            r3_path = nav_share / 'params/multi_robot/robot3_safety.yaml'
            if r3_path.is_file():
                r3_poly = yaml.safe_load(r3_path.read_text(encoding='utf-8'))['footprint_m']
                footprints['robot3'] = [max(abs(x) for x, _ in r3_poly), max(abs(y) for _, y in r3_poly)]
        later.append(Node(
            package='repair_navigation', executable='encounter_coordinator', output='screen',
            parameters=[{
                'use_sim_time': True,
                'robots': robots,
                'safety_verified': verified,
                'half_length': base_hl,
                'half_width': base_hw,
                'robot_footprints': json.dumps(footprints),
            }],
        ))
    if 'vision' in roles:
        later.append(_launch('repair_bringup', 'pc_c.launch.py',
                             {'use_fake': arg('use_fake'), 'weights': arg('weights'),
                              'toolbox_weights': arg('toolbox_weights'), 'retail_weights': arg('retail_weights'),
                              'stock_box_weights': arg('stock_box_weights'),
                              'device': arg('device'), 'depth_fallback': arg('depth_fallback')}))
    if demo:
        later.extend(control)
    if not later:
        return out
    if fake or not on('wait_ready'):
        return out + later
    topics = ['/clock'] + ([f'/{r}/scan' for r in mine] if nav else [])
    gate = ExecuteProcess(cmd=['ros2', 'run', 'repair_bringup', 'wait_ready', '--topics', *topics,
                               '--timeout', arg('ready_timeout')], name='wait_ready', output='screen')

    def after(event, _context):
        if event.returncode == 0:
            if demo and 'sim' in roles and os.environ.get('REPAIR_DEMO_DISTRIBUTED') == '1':
                (Path(os.environ['REPAIR_DEMO_SESSION']) / 'gpu_ready').touch()
            return [LogInfo(msg=f'[up] Isaac 준비됨 → 주행 · 팔 · 비전 시작 ({len(later)}개)')] + later
        return [LogInfo(msg='[up] Isaac 준비 확인 실패 → 주행 · 팔 · 비전을 켜지 않고 종료 '
                            '(Isaac Play · ROS_DOMAIN_ID · 유선 연결 확인 · 다시 실행)'), Shutdown()]
    return out + [gate, RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=after))]


def generate_launch_description():
    d = DeclareLaunchArgument
    return LaunchDescription([
        d('layout', default_value='', description='deploy.yaml 배치 (비우면 default_layout)'),
        d('host', default_value='', description='이 PC 이름 (비우면 IP 로 자동)'),
        d('robots', default_value='', description='쉼표 목록 · 비우면 robots.yaml active · 모든 PC 가 같게'),
        d('use_fake', default_value='false', description='Isaac 없이 fake 주행 · 팔 · 비전 · 장비'),
        d('isaac', default_value='true', description='sim 역할 PC 에서 Isaac 도 이 launch 로 띄움 (false = 따로 실행)'),
        d('tray_profile', default_value='pocket', choices=['pocket']),
        d('nav_profile', default_value='baseline', choices=['baseline', 'anticipatory']),
        d('play_on_start', default_value='true', choices=['true', 'false']),
        d('demo_isaac_only', default_value='false'),
        d('demo_autoplay', default_value='false'),
        d('isaac_args', default_value='', description='run_isaac.sh 에 넘길 인자 (예: --headless)'),
        d('wait_ready', default_value='true', description='/clock · scan 확인 뒤 주행 · 팔 · 비전 시작'),
        d('ready_timeout', default_value='600', description='Isaac 로딩 기다리는 최대 초'),
        d('stock_validation', default_value='false', choices=['true', 'false']),
        d('real_mode', default_value='false', description='true 면 provisional(추정) 좌표 이동 거절 · 실측 확정 뒤 켬'),
        d('cooperative_transport', default_value='false'),
        d('gui', default_value='true'),
        d('web', default_value='true'),
        d('web_port', default_value='8080'),
        d('db_path', default_value=os.path.expanduser('~/.ros/repair.db')),
        d('apply_demo_inventory', default_value='false'),
        d('capabilities_profile', default_value='', choices=['', 'real', 'fake', 'fake_slots', 'isaac_slots']),
        d('runtime_preflight', default_value='true'),
        d('toolbox_direct_approach', default_value='false'),
        d('toolbox_supply_only', default_value='false'),
        d('toolbox_batch_cleanup', default_value='false'),
        d('weights', default_value=''),
        d('toolbox_weights', default_value=''),
        d('retail_weights', default_value=''),
        d('stock_box_weights', default_value=''),
        d('device', default_value='cuda:0'),
        d('depth_fallback', default_value='off', choices=['off', 'model_missing', 'all']),
        d('manip_task', default_value='false'),
        d('scan_refine', default_value='', choices=['', 'true', 'false']),
        d('terminal_recovery', default_value='', choices=['', 'true', 'false']),
        d('nav2_params_file', default_value=''),
        d('move_to_params_file', default_value=''),
        d('lidar_icp', default_value='', choices=['', 'true', 'false']),
        d('sensor_odom', default_value='', choices=['', 'true', 'false']),
        d('isolated_local_escape', default_value='', choices=['', 'true', 'false']),
        d('isolated_escape_body_bounds', default_value=''),
        d('encounter_yield', default_value='', choices=['', 'true', 'false']),
        d('encounter_safety_verified', default_value='', choices=['', 'true', 'false']),
        d('forward_vision', default_value='', choices=['', 'true', 'false']),
        d('vision_slowdown', default_value='', choices=['', 'true', 'false']),
        d('nav_vision_weights', default_value=''),
        d('sensor_config', default_value='', description='Verified Isaac sensor YAML keyed by robot'),
        d('wheel_kinematics_dir', default_value='', description='Directory of verified <robot>.yaml wheel calibrations'),
        d('wheel_kinematics_file', default_value='', description='Wheel calibration override for one robot'),
        d('require_sim_mode', default_value='true'),
        OpaqueFunction(function=setup),
    ])
