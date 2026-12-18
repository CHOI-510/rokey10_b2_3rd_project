"""Isaac Sim 진입점 (PC A)

실행 (Isaac 터미널 · 환경 정리는 run_isaac.sh 가 함):
  isaacpjt/repair_shop/run_isaac.sh            # ROS_DOMAIN_ID=138 ... 처럼 앞에 붙이면 단독 테스트

규칙
- isaac_python(3.11) 전용. ROS 쪽 setup_env.sh 를 source 한 터미널에서 실행하지 말 것
- 표준 메시지만 사용 (repair_interfaces import 금지) → 커스텀 인터페이스는 전부 src/ 노드가 처리
- 로봇 namespace · 스폰 위치는 sim_config.yaml (= repair_common/config/robots.yaml 와 같은 이름)

0.5차: 장면(env_usd) 하나 = 우현 맵 장면 + 상엽 팔 동작. 팔은 /<ns>/arm_cmd 를 받으면 ArmTask 로 실행.
"""
import argparse
import json
import math
import os
import sys
from contextlib import ExitStack
from importlib.util import find_spec
from pathlib import Path
from uuid import uuid4

import yaml

from spawn import load_config, select_robots

parser = argparse.ArgumentParser(description='Run the Isaac repair shop scene')
parser.add_argument('--retail-tray-demo', action='store_true', help='Run the isolated robot1 trolley bottle demo')
parser.add_argument('--nav-camera', action='store_true', help='Publish front D455 RGB for each active robot')
parser.add_argument('--nav-camera-depth', action='store_true', help='Publish front D455 RGB, aligned depth, calibration and optical TF')
parser.add_argument('--headless', action='store_true', help='Run without opening the Isaac GUI')
parser.add_argument('--wrist-camera', action='store_true', help='Publish RGB-D from a preconfigured wrist D455')
parser.add_argument('--scene-usd', help='Use a separate, preconfigured scene USD')
parser.add_argument('--environment', choices=('legacy', 'unified'), default='legacy',
                    help='Opt into the trial payload and tray layout')
parser.add_argument('--live-exchange', help=argparse.SUPPRESS)
parser.add_argument('--skill-plan', help='Standalone stage YAML; requires one robot and rendering')
parser.add_argument('--tray-profile', choices=('pocket',))
parser.add_argument('--robots', help='Comma-separated robot names from sim_config.yaml')
parser.add_argument('--navigation-robots',
                    help='Comma-separated subset of spawned robots with navigation enabled')
parser.add_argument('--stock-validation', action='store_true',
                    help='Exercise unsurveyed stock paths in Isaac with runtime safety checks active')
parser.add_argument('--sensor-odom', action='store_true',
                    help='Use Isaac wheel and IMU inputs with ROS sensor_odom:=true')
parser.add_argument('--sensor-config', help='YAML mapping robot names to verified SensorInput arguments')
parser.add_argument('--physics-lidar', action='store_true',
                    help='Use PhysX planar scans with the USD scene delegate')
parser.add_argument('--export-collision-maps', help='Write 5 cm collision maps and exit without motion')
parser.add_argument('--physics-lidar-noise-sigma', type=float, default=0.0,
                    help='Gaussian distance noise sigma in meters (PhysX lidar only; default: 0)')
parser.add_argument('--play-on-start', action='store_true',
                    help='Start the timeline after scene initialization (automated validation)')
parser.add_argument('--worker-walk', action=argparse.BooleanOptionalAction, default=None,
                    help='Enable the Worker1 walking routine (default: stationary workers)')
parser.add_argument('--no-cctv', action='store_true', help='Skip surveillance cameras for a sensor-only run')
parser.add_argument('--no-render', action='store_true',
                    help='Skip RTX rendering steps for high-speed headless physics integration tests')
parser.add_argument('--render-every', type=int, default=1, metavar='N',
                    help='Render one of every N physics steps; cameras and scene ROS graphs follow the rendered rate')
parser.add_argument('--gui-view', help='Start the GUI viewport at a named sim_config.yaml gui_views entry')
parser.add_argument('--park-vehicle', action='append', default=[], metavar='VEHICLE=LIFT',
                    help='Start with a vehicle already docked on a lift instead of entering; repeatable')
parser.add_argument('--preplace', action='append', default=[], metavar='ITEM=X,Y,Z',
                    help='Start with an item resting at a world position (m), such as a toolbox already '
                         'handed off on a worker tray; repeatable')
parser.add_argument('--sim-telemetry-file', default='',
                    help='Optional JSON path to periodically dump live item/bumper/robot poses for automated checks')
args, kit_args = parser.parse_known_args()
# tee 로 받으면 stdout 이 블록 버퍼라 Isaac 종료 때 마지막 로그가 사라진다 → 줄 단위로 내보냄
if hasattr(sys.stdout, 'reconfigure'):
    sys.stdout.reconfigure(line_buffering=True)
if args.render_every < 1:
    parser.error('--render-every must be at least 1')
if not (0.0 <= args.physics_lidar_noise_sigma < float('inf')):
    parser.error('--physics-lidar-noise-sigma must be finite and non-negative')
if args.physics_lidar_noise_sigma and not args.physics_lidar:
    parser.error('--physics-lidar-noise-sigma requires --physics-lidar')
if args.physics_lidar:
    kit_args.append('--/app/useFabricSceneDelegate=false')
if args.retail_tray_demo:
    if (args.robots not in (None, 'robot1') or args.tray_profile
            or args.skill_plan or args.scene_usd or args.sensor_odom or args.no_render
            or args.environment != 'legacy'):
        parser.error('--retail-tray-demo requires robot1, the registered scene and rendering')
    args.robots = 'robot1'
    args.play_on_start = True
cfg = load_config('stable' if args.retail_tray_demo else args.tray_profile)
from simulation.core.physics_config import simulation_rates
try:
    physics_hz, rendering_hz = simulation_rates(cfg)
except (KeyError, TypeError, ValueError) as exc:
    parser.error(str(exc))
from simulation.core.preplace import parse_park_vehicles, parse_preplace
try:
    preplace = parse_preplace(args.preplace, cfg.get('items') or {})
    parked_vehicles = parse_park_vehicles(args.park_vehicle, cfg.get('equipment') or {})
except ValueError as exc:
    parser.error(str(exc))
if args.gui_view and args.gui_view not in (cfg.get('gui_views') or {}):
    parser.error(f'--gui-view {args.gui_view} is not defined in sim_config.yaml gui_views')
# Keep the Kit frame cap aligned with the configured rendering rate.
if not args.no_render:
    kit_args = [arg for arg in kit_args if not arg.startswith((
        '--/app/runLoops/main/rateLimitFrequency=',
        '--/app/runLoops/main/rateLimitEnabled='))]
    kit_args.extend(['--/app/runLoops/main/rateLimitEnabled=true',
                     f'--/app/runLoops/main/rateLimitFrequency={rendering_hz:g}'])
if args.stock_validation and (args.retail_tray_demo or args.skill_plan or args.scene_usd or args.no_render
                              or cfg.get('tray_profile') != 'pocket'):
    parser.error('--stock-validation requires the rendered Common scene and Pocket tray')
cfg['stock_validation'] = args.stock_validation
if args.stock_validation:
    print('[stock] Isaac validation mode enabled; surveyed status is unchanged', flush=True)
if args.retail_tray_demo:
    from shop_config import location

    cfg['standalone_spawn'] = location('retail_trolley_demo')
    cfg['retail_tray_demo_active'] = True
    cfg['unified_env']['bumper_transport']['enabled'] = False
if args.scene_usd:
    from pathlib import Path

    cfg["env_usd"] = str(Path(args.scene_usd).resolve())
cfg["environment"] = args.environment
if (cfg.get('unified_env') or {}).get('enabled', False):
    if '--/app/useFabricSceneDelegate=false' not in kit_args:
        kit_args.append('--/app/useFabricSceneDelegate=false')
    if not args.no_render:
        # Fabric 비활성화 시 RTX Lidar 대신 PhysX 평면 라이다를 자동 활성화해 Nav2(/robotN/scan)가 즉시 동작하게 한다.
        args.physics_lidar = True
try:
    select_robots(cfg, args.robots)
except ValueError as exc:
    parser.error(str(exc))
spawned = {robot['name'] for robot in cfg['robots']}
navigation_robots = spawned
if args.navigation_robots is not None:
    names = [name.strip() for name in args.navigation_robots.split(',') if name.strip()]
    navigation_robots = set(names)
    if not names or len(names) != len(navigation_robots) or navigation_robots - spawned:
        parser.error('--navigation-robots must be a nonempty, unique subset of spawned robots')
standalone = None
if args.live_exchange and not args.skill_plan:
    parser.error('--live-exchange requires --skill-plan')
if args.skill_plan:
    from shop_config import location
    from standalone_plan import StandalonePlan, read_plan

    if len(spawned) != 1 or args.no_render or args.sensor_odom:
        parser.error('--skill-plan requires one robot, rendering, and no sensor odometry')
    if not cfg['spawn_from_config'] or cfg.get('build_graphs') or args.scene_usd:
        parser.error('--skill-plan requires the registered runtime scene and configured spawn')
    try:
        plan = read_plan(args.skill_plan, cfg, live=bool(args.live_exchange))
        cfg['standalone_spawn'] = location(plan['start_at'])
        cfg['standalone_fixture'] = plan.get('fixture')
    except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError) as exc:
        parser.error(f'--skill-plan: {exc}')
    # spawn_world disables the standalone robot's drive graph, including LaserTF.
    navigation_robots = set()
    cfg['standalone_toolbox_drive'] = any(stage['skill'] == 'toolbox_approach' for stage in plan['stages'])
    standalone = StandalonePlan(plan['stages'], exchange=args.live_exchange)
    cfg['unified_env']['bumper_transport']['enabled'] = False

if args.retail_tray_demo:
    navigation_robots = set()
if standalone is not None or args.retail_tray_demo:
    cfg.setdefault('worker_walk', {})['enabled'] = False
elif args.worker_walk is not None:
    cfg.setdefault('worker_walk', {})['enabled'] = args.worker_walk

cfg['require_selected_robots'] = args.robots is not None or args.sensor_odom
if args.sensor_odom:
    if find_spec('sensor_input') is None:
        parser.error('--sensor-odom is unavailable until the Isaac sensor input module is integrated. '
                     'For Ground Truth use ROS sensor_odom:=false.')
    if not args.sensor_config:
        parser.error('--sensor-odom requires --sensor-config with verified settings per robot')
    try:
        with open(args.sensor_config, encoding='utf-8') as stream:
            sensor_configs = yaml.safe_load(stream)
        for name in navigation_robots:
            settings = sensor_configs[name]
            required = {'articulation_root', 'imu_parent', 'imu_frame', 'wheel_names',
                        'angular_velocity_variance', 'linear_acceleration_variance'}
            if not isinstance(settings, dict) or not required <= settings.keys():
                raise ValueError(f'{name}: missing required SensorInput arguments')
            if settings.keys() - required - {'publish_hz'}:
                raise ValueError(f'{name}: unknown SensorInput arguments')
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        parser.error(f'--sensor-config: {exc}')
elif args.sensor_config:
    parser.error('--sensor-config requires --sensor-odom')

from simulation.core.simulation_app import create_simulation_app
from simulation.core.simulation_loop import simulation_steps
from simulation.robots.robot_factory import robot_contexts

simulation_app = create_simulation_app(
    headless=args.headless, enable_cameras=True, enable_motion_bvh=True, extra_args=kit_args)

try:
    # SimulationApp 생성 이후에만 omni / isaacsim 모듈 import 가능
    from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

    enable_extension('isaacsim.ros2.bridge')
    if any(robot.get('hardware') == 'suction' for robot in cfg['robots']):
        enable_extension('isaacsim.robot.surface_gripper')
    if not args.no_render:
        enable_extension('isaacsim.sensors.rtx')
    simulation_app.update()                      # bridge 가 켜진 뒤에 rclpy import (arm_link)

    import time  # noqa: E402

    from arm_link import world_pose
    from bridges.manipulator_bridge import SkillExecutor
    from graphs import build_robot_graph  # noqa: E402
    from spawn import spawn_world  # noqa: E402
except BaseException:
    simulation_app.close()
    raise


def apply_gui_view(view):
    """Point the GUI perspective camera at a configured eye/target (session layer only)."""
    import numpy as np
    import omni.usd
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Usd, UsdGeom

    set_camera_view(eye=np.array(view['eye'], dtype=float), target=np.array(view['target'], dtype=float))
    focal_length = view.get('focal_length_mm')
    if focal_length:
        stage = omni.usd.get_context().get_stage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            UsdGeom.Camera(stage.GetPrimAtPath('/OmniverseKit_Persp')).GetFocalLengthAttr().Set(float(focal_length))


PREPLACE_STEP = 30          # physics steps after start, once the rigid bodies are live


def main(resources):
    cfg['_live_timing'] = True
    cfg['physics_lidar'] = args.physics_lidar
    world = spawn_world(cfg)                 # 환경 · 로봇 · 품목 (spawn_from_config: false 면 env_usd 만)
    render_period = 8 if args.no_render else args.render_every
    print(f'[run_sim] physics={1.0 / world.get_physics_dt():g}Hz '
          f'rendering={1.0 / world.get_rendering_dt() / render_period:g}Hz', flush=True)
    if args.retail_tray_demo:
        from isaacsim.core.utils.stage import get_current_stage
        from retail_tray_demo import prepare

        color_view = prepare(get_current_stage(), cfg, headless=args.headless)
        if color_view is not None:
            resources.callback(color_view.destroy)
    worker_runner = None
    if standalone is None and not args.retail_tray_demo:
        from isaacsim.core.utils.stage import get_current_stage
        from worker_motion import ensure_person_obstacle

        stage = get_current_stage()
        people = list(cfg.get('worker_obstacle_prims', []))
        if (cfg.get('customer') or {}).get('enabled', False):
            people.append(cfg['customer']['prim'])
        for person in people:
            ensure_person_obstacle(stage, person)
    worker_cfg = cfg.get('worker_walk', {})
    if worker_cfg.get('enabled', False):
        from isaacsim.core.utils.stage import get_current_stage
        from worker_motion import WorkerWalkRunner

        worker_runner = WorkerWalkRunner(get_current_stage(), worker_cfg)
    equip_cfg = {}
    if cfg.get('equipment'):                 # 리프트 등 장비는 Play 전에 장면에 불러온다 (equipment_link · lift_setup)
        from equipment_link import spawn_equipment
        equip_cfg = spawn_equipment(cfg['equipment'])
    if cfg.get('build_graphs', False):
        for robot in cfg['robots']:
            build_robot_graph(robot, cfg)    # 로봇별 ROS2 Bridge OmniGraph (namespace 적용)
    sensors = []
    if args.sensor_odom:
        from isaacsim.core.utils.stage import get_current_stage
        from sensor_input import SensorInput

        stage = get_current_stage()
        for robot in cfg['robots']:
            if robot['name'] not in navigation_robots:
                continue
            sensor = SensorInput(stage=stage, namespace=robot['name'], robot_prim=robot['prim'],
                                 **sensor_configs[robot['name']])
            resources.callback(sensor.close)
            sensors.append(sensor)
    suction_paths = {}
    if (cfg.get('unified_env') or {}).get('enabled', False):
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import Usd
        from robot_hardware import install_surface_gripper

        stage = get_current_stage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for robot in cfg['robots']:
                if robot.get('hardware') == 'suction':
                    suction_paths[robot['name']] = install_surface_gripper(stage, robot['prim'])
    world.reset()
    suction_views = {}
    if suction_paths:
        from isaacsim.robot.surface_gripper import GripperView

        for robot_name, path in suction_paths.items():
            view = GripperView(paths=path)
            view.set_surface_gripper_properties(
                max_grip_distance=[0.012], coaxial_force_limit=[900.0],
                shear_force_limit=[450.0], retry_interval=[0.5])
            suction_views[robot_name] = view
        print(f'[run_sim] SurfaceGripper: {suction_paths}', flush=True)
    if fixture := cfg.get('standalone_fixture'):
        from arm_link import resolve_rigid_body_path, set_world_pose

        item = cfg['items'][fixture['item']]
        if item.get('blocked_reason') or item.get('teleport'):
            raise ValueError('fixture requires an existing physically graspable item')
        body = resolve_rigid_body_path(item['prim'])
        if world_pose(body) is None:
            raise ValueError(f'fixture item missing: {body}')
        half = fixture["yaw_rad"] / 2
        set_world_pose(body, fixture["world_xyz_m"], [math.cos(half), 0, 0, math.sin(half)])
        print(f'[standalone] FIXTURE_APPLIED item={fixture["item"]}; no grasp or seating asserted', flush=True)
    for sensor in sensors:
        sensor.reset()
    if args.export_collision_maps:
        if not args.physics_lidar or not args.sensor_odom or not sensors:
            raise ValueError('Map export requires the sensor-mode PhysX LiDAR scene')
        try:
            from collision_map_export import export

            world.play()
            world.step(render=False)
            export(cfg['robots'], args.export_collision_maps)
        except Exception:
            import traceback

            traceback.print_exc()
            sys.stderr.flush()
            raise
        return

    if not args.no_render and not args.no_cctv and standalone is None:
        try:
            from cctv_setup import install_cctv

            cctv_config = Path(__file__).resolve().parents[2] / 'repair_common' / 'config' / 'cctv.yaml'
            with cctv_config.open(encoding='utf-8') as stream:
                cctv = install_cctv(yaml.safe_load(stream) or {})
            resources.callback(cctv.close)
            simulation_app.update()
        except Exception as exc:
            print(f'[cctv] 활성화 실패 (로봇 시뮬레이션은 계속): {exc}', flush=True)

    arms = []
    arms_by_name = {}
    from wrist_cam_bridge import WristCamBridge

    retail_camera = None
    if args.retail_tray_demo:
        from retail_tray_demo import RetailColorBridge

    for context in robot_contexts(world, cfg):
        robot = context.robot_config
        arm = SkillExecutor(context, local_only=standalone is not None)
        arm.surface_gripper = suction_views.get(robot['name'])
        resources.callback(arm.close)
        arms.append(arm)
        arms_by_name[robot['name']] = arm
        if args.retail_tray_demo:
            retail_camera = wcam = RetailColorBridge(arm.link.node, robot, cfg)
        else:
            wcam = WristCamBridge(arm.link.node, robot, cfg,
                                  local_only=standalone is not None and not args.live_exchange)
        if not args.no_render:
            arm.toolbox_camera = wcam
        resources.callback(wcam.close)

    from shop_config import names

    shuffle = None
    if (os.environ.get(names.WORKBENCH_SHUFFLE_ENV, '1') == '1'
            and standalone is None and not args.retail_tray_demo):
        from workbench_shuffle import WorkbenchShuffle

        shuffle = WorkbenchShuffle(world)
        resources.callback(shuffle.close)

    clock_pub = None
    if args.live_exchange or args.retail_tray_demo:
        from rosgraph_msgs.msg import Clock

        clock_pub = arms[0].link.node.create_publisher(Clock, '/clock', 10)

    coop_runner = None
    if ((cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('enabled', False):
        from coop_task_runner import CoopTaskRunner
        coop_runner = CoopTaskRunner(world, arms_by_name, cfg)
        coop_runner.attach_physics(world)
        resources.callback(coop_runner.close)
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String

    mode_publishers = []
    gt_pose_publishers = []
    arm_health = []
    drive_session = uuid4().hex
    active_mode = 'sensor' if args.sensor_odom else 'ground_truth'
    for arm in arms:
        name = arm.rcfg['name']
        publisher = arm.link.node.create_publisher(String, f'/{name}/drive_mode', 1)
        mode = active_mode if name in navigation_robots else 'parked'
        mode_publishers.append((publisher, String(data=f'{mode}:{drive_session}')))
        gt_pub = arm.link.node.create_publisher(PoseStamped, f'/{name}/sim_gt_pose', 10)
        gt_pose_publishers.append((arm, gt_pub))
        if standalone is None:
            arm_health.append((arm, arm.link.node.create_publisher(String, f'/{name}/arm_readiness', 10)))

    lidars = []
    if args.physics_lidar:
        import omni.usd
        from physics_lidar import PhysicsLidar
        stage = omni.usd.get_context().get_stage()
        for arm in arms:
            if arm.rcfg['name'] not in navigation_robots and not cfg.get('standalone_toolbox_drive'):
                continue
            try:
                lidars.append(PhysicsLidar(arm.link.node, stage, arm.rcfg,
                                           noise_sigma=args.physics_lidar_noise_sigma, arm=arm))
            except (KeyError, ValueError) as exc:
                print(f'[run_sim] {arm.rcfg["name"]} PhysX scan 비활성화: {exc}', flush=True)
    equipment = []
    if equip_cfg and standalone is None:     # 리프트 · 차량 명령 수신 (/<장비>/equip_cmd)
        from equipment_link import EquipmentRunner
        for eid, ec in equip_cfg.items():
            route_data = cfg.get('vehicle_guide_route_data') if eid == 'car_1' else None
            if eid in parked_vehicles:
                ec = {**ec, 'start': parked_vehicles[eid]}
            runner = EquipmentRunner(eid, ec, route_data=route_data)
            resources.callback(runner.link.close)
            equipment.append(runner)
    if args.nav_camera or args.nav_camera_depth:
        if args.no_render:
            print('[run_sim] Front D455 RGB/RGB-D unavailable: --no-render disables camera rendering', flush=True)
        else:
            try:
                from nav_camera import enable_rgb

                depth_nodes = {arm.rcfg['name']: arm.link.node for arm in arms} if args.nav_camera_depth else None
                enable_rgb(cfg['robots'], load_config(), depth_nodes=depth_nodes,
                           render_every=args.render_every)
            except Exception as exc:
                print(f'[run_sim] Front camera setup failed: {exc}', flush=True)

    print(f'[run_sim] 로봇 {[r["name"] for r in cfg["robots"]]} · grasp_mode={cfg.get("grasp_mode", "attach")}')

    demo_session = os.environ.get('REPAIR_DEMO_SESSION')
    demo_subscription = None
    demo_restarting = False
    demo_stopped = False
    if demo_session:
        import omni.timeline

        session = Path(demo_session)
        demo_played = False

        def demo_timeline_event(event):
            nonlocal demo_played, demo_stopped, demo_restarting
            if event.type == int(omni.timeline.TimelineEventType.STOP) and demo_played and not demo_stopped:
                demo_stopped = True
                (session / 'stopped').touch()
            elif event.type == int(omni.timeline.TimelineEventType.PLAY):
                if demo_stopped:
                    demo_restarting = True
                    (session / 'restart').touch()
                elif not demo_played:
                    demo_played = True
                    (session / 'playing').touch()

        timeline = omni.timeline.get_timeline_interface()
        demo_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(
            demo_timeline_event, name='repair_demo_timeline')
        resources.callback(demo_subscription.unsubscribe)

    if args.gui_view and not args.headless:
        try:
            apply_gui_view(cfg['gui_views'][args.gui_view])
        except Exception as exc:  # noqa: BLE001  (a viewpoint must never stop the simulation)
            print(f'[run_sim] GUI view {args.gui_view} not applied: {exc}', flush=True)

    if args.play_on_start or standalone is not None:
        world.play()

    if sensors:
        from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager

        previous_time = world.current_time

        def step_sensors(*_event):
            nonlocal previous_time
            now = world.current_time
            if now < previous_time:
                for sensor in sensors:
                    sensor.reset()
            previous_time = now
            if world.is_playing():
                for sensor in sensors:
                    sensor.step(now)

        callback = SimulationManager.register_callback(
            step_sensors, event=IsaacEvents.POST_PHYSICS_STEP, name='navigation_sensor_input')
        resources.callback(SimulationManager.deregister_callback, callback)

    next_heartbeat = 0.0
    next_gt_pose = 0.0
    next_telemetry = 0.0
    telemetry_items = {}
    if args.sim_telemetry_file:
        from shop_config import load_common

        locations = load_common('locations.yaml')['items']
        telemetry_items = {name: entry['prim'] for name, entry in cfg['items'].items()
                           if name in locations and not locations[name].get('legacy') and entry.get('prim')}
        telemetry_items['coop_bumper'] = (
            ((cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('bumper_rb_prim')
            or '/World/coop_bumper')
    from simulation.core.loop_profile import loop_profile

    profile = loop_profile()
    for step in simulation_steps(simulation_app, world, no_render=args.no_render, render_every=args.render_every):
        profile.mark('render_step' if step % render_period == 0 else 'physics_step')
        if preplace and step == PREPLACE_STEP:
            from arm_link import resolve_rigid_body_path, set_world_pose
            for name, position in preplace:
                body = resolve_rigid_body_path(cfg['items'][name]['prim'])
                pose = world_pose(body)
                if pose is None:
                    raise RuntimeError(f'--preplace item {name} has no rigid body at {body}')
                set_world_pose(body, position, pose[1])
                print(f'[run_sim] {name} 시작 위치 지정: {position} m', flush=True)
        if demo_restarting:
            return
        if demo_stopped:
            continue
        wall = time.monotonic()
        if wall >= next_gt_pose:
            next_gt_pose = wall + 0.04
            from arm_link import robot_base_path
            for arm_obj, gt_pub in gt_pose_publishers:
                bp = world_pose(robot_base_path(arm_obj.rcfg))
                if bp is not None:
                    ps = PoseStamped()
                    ps.header.frame_id = 'map'
                    capture_time = float(world.current_time)
                    ps.header.stamp.sec = int(capture_time)
                    ps.header.stamp.nanosec = int((capture_time % 1.0) * 1e9)
                    ps.pose.position.x = float(bp[0][0])
                    ps.pose.position.y = float(bp[0][1])
                    ps.pose.position.z = float(bp[0][2])
                    ps.pose.orientation.w = float(bp[1][0])
                    ps.pose.orientation.x = float(bp[1][1])
                    ps.pose.orientation.y = float(bp[1][2])
                    ps.pose.orientation.z = float(bp[1][3])
                    gt_pub.publish(ps)
        if args.sim_telemetry_file and wall >= next_telemetry:
            next_telemetry = wall + 0.5
            try:
                from arm_link import robot_base_path
                snap = {'sim_time': float(world.current_time), 'robots': {}, 'items': {}}
                for a in arms:
                    rn = a.rcfg['name']
                    bp = world_pose(robot_base_path(a.rcfg))
                    tp = world_pose(a.rcfg.get('base_tray_prim', ''))
                    snap['robots'][rn] = {
                        'base_pos': bp[0].round(4).tolist() if bp is not None else None,
                        'tray_pos': tp[0].round(4).tolist() if tp is not None else None,
                        'held_in_base_tray': bool(a.held.get('in_base_tray')),
                        'coop_locked': bool(a.coop_locked),
                        'arm_readiness': a.readiness(),
                    }
                for ikey, ipath in telemetry_items.items():
                    ip = world_pose(ipath)
                    if ip is not None:
                        snap['items'][ikey] = ip[0].round(4).tolist()
                tmp_p = f'{args.sim_telemetry_file}.tmp'
                with open(tmp_p, 'w', encoding='utf-8') as tf:
                    json.dump(snap, tf)
                os.replace(tmp_p, args.sim_telemetry_file)
            except Exception:  # noqa: BLE001
                pass
        if wall >= next_heartbeat:
            for publisher, message in mode_publishers:
                publisher.publish(message)
            if world.is_playing():
                for arm, publisher in arm_health:
                    publisher.publish(String(data=json.dumps(arm.readiness())))
            next_heartbeat = wall + 0.2
        profile.mark('publish')
        if world.is_playing():
            if clock_pub:
                clock = Clock()
                stamp = int(world.current_time * 1e9)
                clock.clock.sec, clock.clock.nanosec = divmod(stamp, 10**9)
                clock_pub.publish(clock)
            if coop_runner is not None:
                coop_runner.step()
            for a in arms:
                try:
                    a.step()
                except Exception:                     # 진단: 팔 루프 예외가 조용히 묻히지 않게
                    import traceback
                    print(f'[run_sim] {a.rcfg["name"]} 팔 step 예외', flush=True)
                    traceback.print_exc()
                    sys.stdout.flush()
                    raise
            if retail_camera is not None:
                retail_camera.publish_preview(world.current_time)
            if standalone is not None and standalone.step(arms[0]):
                return
            profile.mark('arms')
            for lidar in lidars:
                lidar.step(world.current_time)
            profile.mark('lidar')
        if shuffle is not None:
            shuffle.step()
        sim_time = world.current_time if world.is_playing() else None
        for e in equipment:
            e.step(sim_time)
        if worker_runner is not None:
            vehicle_busy = any(
                runner.eid in worker_runner.vehicle_ids
                and equip_cfg.get(runner.eid, {}).get('kind') == 'vehicle'
                and runner.cur is not None
                for runner in equipment
            )
            worker_runner.step(sim_time, vehicle_busy)
        profile.mark('equipment')
        profile.frame(float(world.current_time))


if __name__ == '__main__':
    with ExitStack() as resources:
        resources.callback(simulation_app.close)
        main(resources)
