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
import sys
from contextlib import ExitStack
from importlib.util import find_spec
from pathlib import Path
from uuid import uuid4

import yaml

from spawn import load_config, select_robots

parser = argparse.ArgumentParser(description='Run the Isaac repair shop scene')
parser.add_argument('--nav-camera', action='store_true', help='Publish front D455 RGB for each active robot')
parser.add_argument('--headless', action='store_true', help='Run without opening the Isaac GUI')
parser.add_argument('--wrist-camera', action='store_true', help='Publish RGB-D from a preconfigured wrist D455')
parser.add_argument('--retail-tray-demo', action='store_true', help='Stage the retail items and run the bottle pick demo with robot1')
parser.add_argument('--scene-usd', help='Use a separate, preconfigured scene USD')
parser.add_argument('--environment', choices=('legacy', 'unified'), default='legacy',
                    help='Opt into the trial payload and tray layout')
parser.add_argument('--robots', help='Comma-separated robot names from sim_config.yaml')
parser.add_argument('--navigation-robots',
                    help='Comma-separated subset of spawned robots with navigation enabled')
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
parser.add_argument('--no-render', action='store_true',
                    help='Skip RTX rendering steps for high-speed headless physics integration tests')
parser.add_argument('--sim-telemetry-file', default='',
                    help='Optional JSON path to periodically dump live item/bumper/robot poses for automated checks')
args, kit_args = parser.parse_known_args()
# tee 로 받으면 stdout 이 블록 버퍼라 Isaac 종료 때 마지막 로그가 사라진다 → 줄 단위로 내보냄
if hasattr(sys.stdout, 'reconfigure'):
    sys.stdout.reconfigure(line_buffering=True)
if not (0.0 <= args.physics_lidar_noise_sigma < float('inf')):
    parser.error('--physics-lidar-noise-sigma must be finite and non-negative')
if args.physics_lidar_noise_sigma and not args.physics_lidar:
    parser.error('--physics-lidar-noise-sigma requires --physics-lidar')
if args.physics_lidar:
    kit_args.append('--/app/useFabricSceneDelegate=false')
cfg = load_config()
if args.retail_tray_demo:
    if args.environment != 'legacy' or args.robots not in (None, 'robot1') or args.no_render:
        parser.error('--retail-tray-demo requires robot1, rendering and the default environment')
    args.robots = 'robot1'
    args.play_on_start = True
    cfg['worker_walk']['enabled'] = False
    cfg['unified_env']['robot_hardware']['pedestal'] = 'tray'
    layout = Path(__file__).resolve().parents[2] / 'repair_common/config/locations.yaml'
    with layout.open(encoding='utf-8') as stream:
        dock = yaml.safe_load(stream)['locations']['retail_trolley_demo']
    cfg['retail_tray_demo']['robot_pose'] = [dock[key] for key in ('x', 'y', 'yaw')]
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

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({
    'headless': args.headless,
    'enable_cameras': True,
    'enable_motion_bvh': True,
    'extra_args': kit_args,
})

try:
    # SimulationApp 생성 이후에만 omni / isaacsim 모듈 import 가능
    from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

    enable_extension('isaacsim.ros2.bridge')
    if not args.no_render:
        enable_extension('isaacsim.sensors.rtx')
    simulation_app.update()                      # bridge 가 켜진 뒤에 rclpy import (arm_link)

    import time  # noqa: E402

    from arm_link import (ArmLink, ArmTask, HomeTimer, home_result, q_mul, q_rot, set_world_pose,  # noqa: E402
                          world_pose)
    try:
        from arm_motion import SmoothArmMotion as ArmMotion  # noqa: E402
    except ImportError:
        from arm_motion import ArmMotion  # noqa: E402
    from graphs import build_robot_graph  # noqa: E402
    from spawn import spawn_world  # noqa: E402
except BaseException:
    simulation_app.close()
    raise


class RobotArm:
    """로봇 1대의 팔 명령 처리 (명령 받기 → ArmTask 실행 → 팔 접기 → 결과 보내기).

    주행 중 팔이 몸체 밖으로 나가 있으면 Nav2 footprint 밖이라 부딪힌다.
    그래서 시작할 때와 pick / place 가 끝날 때마다 home(주행 자세)으로 접은 뒤 결과를 보낸다.
    잡은 공구는 동작이 없는 동안(주행 중)에도 매 프레임 그리퍼를 따라간다.
    """

    def __init__(self, world, rcfg, cfg):
        self.link = ArmLink(rcfg['name'])
        self.motion = ArmMotion(world, rcfg, cfg)
        if hasattr(self.motion, 'attach_physics'):
            self.motion.attach_physics(world)
        self.world = world
        self.rcfg, self.cfg = rcfg, cfg
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.held = {}
        self.task = None
        self.toolbox_camera = None
        self.pending = None
        self.coop_locked = False
        self._start_home()

    def _start_home(self):
        if hasattr(self.motion, 'reset_interpolation'):
            self.motion.reset_interpolation()
        self.homing = True
        self.home_timer = None                # Play 후 첫 프레임부터 셈

    def _follow(self):
        if not (self.attach and self.held.get('item') and 'offset' in self.held):
            return
        tcp = world_pose(self.rcfg['tcp_prim'])
        if tcp is None:
            return
        dp, dq = self.held['offset']
        set_world_pose(self.held['item'], tcp[0] + q_rot(tcp[1], dp), q_mul(tcp[1], dq))

    def _busy(self):
        nxt = self.link.take()
        if nxt:
            self.link.reply(nxt[0], False, 'busy')

    def step(self):
        self.link.spin()
        if hasattr(self.motion, 'coop_paused'):
            self.motion.coop_paused = bool(self.coop_locked)
        if self.coop_locked:
            self._busy()
            return
        if self.homing:
            if self.home_timer is None:
                self.home_timer = HomeTimer(self.world.current_time, time.monotonic())
            r = self.motion.home()
            self._follow()
            now = time.monotonic()
            left = self.home_timer.remaining(self.world.current_time, now)
            if now >= getattr(self, '_home_diag_t', 0.0):           # 진단: 접기 진행 상황 5 s 마다
                self._home_diag_t = now + 5.0
                print(f'[run_sim] {self.rcfg["name"]} 팔 접기 {r} · 남은 {left:.1f}s '
                      f'· pending={self.pending}', flush=True)
            if r == 'running' and left > 0:
                self._busy()
                return
            if r != 'done':
                print(f'[run_sim] {self.rcfg["name"]} 팔 접기 {r} (timeout 또는 fail)', flush=True)
            # 접힌 것까지 확인돼야 ok · stopped. 못 접었으면 주행하면 안 되므로 home_failed · stop_home_failed
            if r == 'done' and self.rcfg['name'] == 'robot3':
                print('[run_sim] robot3 팔 접기 완료 (home=done)', flush=True)
            self.pending = home_result(self.pending, r)
            self.homing = False
            if self.toolbox_camera is not None:
                self.toolbox_camera.scan_home_result(r)
            if self.pending:
                self.link.reply(*self.pending)
                self.pending = None
            return
        if self.task is None:
            if self.toolbox_camera is not None and self.toolbox_camera.scan_id is not None:
                self._busy()
                return
            self._follow()
            cmd = self.link.take()
            if cmd:
                cid, op, arg = cmd[0], cmd[1], cmd[2]
                cv_pose = cmd[3] if len(cmd) >= 4 else None
                if self.link.stop_requested(cid):       # 기다리는 동안 중단됨 → 움직이지 않고 응답
                    self.link.reply(cid, False, 'stopped')
                    return
                if self.rcfg.get('hardware') == 'suction' and op in ('pick', 'place'):
                    self.link.reply(cid, False, 'suction_grasp_not_implemented')
                    return
                if not args.retail_tray_demo and op == 'pick' and arg in ('toolbox_A', 'toolbox_B'):
                    from toolbox_grasp.runtime import ToolboxPick
                    print(f'[toolbox] TOOLBOX_PICK_START {self.rcfg["name"]} {arg}', flush=True)
                    self.task = ToolboxPick(cid, op, arg, self.motion, self.rcfg, self.cfg, self.held,
                                            cv_pose=cv_pose, world=self.world, camera=self.toolbox_camera)
                else:
                    task_type = ArmTask
                    if args.retail_tray_demo:
                        from retail_tray_demo import RetailTask
                        task_type = RetailTask
                    self.task = task_type(cid, op, arg, self.motion, self.rcfg, self.cfg, self.held, cv_pose=cv_pose)
            return
        if self.link.stop_requested(self.task.cid):     # 관제 취소 · 비상정지 → 지금 동작 버리고 접은 뒤 응답
            reason = 'stopped'
            if hasattr(self.task, 'close'):
                self.task.close()
                reason = 'toolbox_stop_unverifiable'
            self.pending = (self.task.cid, False, reason)
            self.task = None
            self._start_home()
            return
        self.task.step(self.world.current_time)
        if self.task.done:
            print(f'[run_sim] {self.rcfg["name"]} {self.task.cid} 동작 종료 ok={self.task.ok} '
                  f'reason={self.task.reason!r} → 접기 시작', flush=True)
            self.pending = (self.task.cid, self.task.ok, self.task.reason)
            self.task = None
            self._start_home()
        else:
            self._busy()


def main(resources):
    cfg['physics_lidar'] = args.physics_lidar
    world = spawn_world(cfg)                 # 환경 · 로봇 · 품목 (spawn_from_config: false 면 env_usd 만)
    if args.retail_tray_demo:
        from isaacsim.core.utils.stage import get_current_stage
        from retail_tray_demo import prepare
        color_view = prepare(get_current_stage(), cfg)
        if color_view is not None:
            resources.callback(color_view.destroy)
    worker_runner = None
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
    world.reset()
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

    if not args.no_render:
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
    wrist_cams = []
    from wrist_cam_bridge import WristCamBridge
    if args.retail_tray_demo:
        from retail_tray_demo import RetailColorBridge as WristCamBridge
    for robot in cfg['robots']:
        arm = RobotArm(world, robot, cfg)
        resources.callback(arm.link.close)
        arms.append(arm)
        arms_by_name[robot['name']] = arm
        wcam = WristCamBridge(arm.link.node, robot, cfg)
        if not args.no_render:
            arm.toolbox_camera = wcam
        resources.callback(wcam.close)
        wrist_cams.append((arm, wcam))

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
    drive_session = uuid4().hex
    active_mode = 'sensor' if args.sensor_odom else 'ground_truth'
    for arm in arms:
        name = arm.rcfg['name']
        publisher = arm.link.node.create_publisher(String, f'/{name}/drive_mode', 1)
        mode = active_mode if name in navigation_robots else 'parked'
        mode_publishers.append((publisher, String(data=f'{mode}:{drive_session}')))
        gt_pub = arm.link.node.create_publisher(PoseStamped, f'/{name}/sim_gt_pose', 10)
        gt_pose_publishers.append((arm, gt_pub))

    lidars = []
    if args.physics_lidar:
        import omni.usd
        from physics_lidar import PhysicsLidar
        stage = omni.usd.get_context().get_stage()
        for arm in arms:
            if arm.rcfg['name'] not in navigation_robots:
                continue
            try:
                lidars.append(PhysicsLidar(arm.link.node, stage, arm.rcfg,
                                           noise_sigma=args.physics_lidar_noise_sigma))
            except (KeyError, ValueError) as exc:
                print(f'[run_sim] {arm.rcfg["name"]} PhysX scan 비활성화: {exc}', flush=True)
    equipment = []
    if equip_cfg:                            # 리프트 · 차량 명령 수신 (/<장비>/equip_cmd)
        from equipment_link import EquipmentRunner
        for eid, ec in equip_cfg.items():
            runner = EquipmentRunner(eid, ec)
            resources.callback(runner.link.close)
            equipment.append(runner)
    if args.nav_camera:
        if args.no_render:
            print('[run_sim] --nav-camera requires rendering', flush=True)
        else:
            try:
                from nav_camera import enable_rgb

                enable_rgb(cfg['robots'], load_config())
            except Exception as exc:
                print(f'[run_sim] Front camera setup failed: {exc}', flush=True)

    print(f'[run_sim] 로봇 {[r["name"] for r in cfg["robots"]]} · grasp_mode={cfg.get("grasp_mode", "attach")}')

    if args.play_on_start:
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
    step_idx = 0
    while simulation_app.is_running():
        step_idx += 1
        # --no-render 모드에서는 물리 8스텝당 1회만 가벼운 앱 틱(OmniGraph/ROS 브리지 갱신)을 돌려 고속 검증한다.
        do_render = (not args.no_render) or (step_idx % 8 == 0)
        world.step(render=do_render)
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
                import json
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
                    }
                bumper_rb = (((cfg.get('unified_env') or {}).get('bumper_transport') or {}).get('bumper_rb_prim')
                             or '/World/coop_bumper')
                for ikey, ipath in (
                    ('driver', '/World/items/driver'),
                    ('wrench', '/World/items/wrench'),
                    ('socket_wrench', '/World/items/socket_wrench'),
                    ('coop_bumper', bumper_rb),
                ):
                    ip = world_pose(ipath)
                    if ip is not None:
                        snap['items'][ikey] = ip[0].round(4).tolist()
                tmp_p = f'{args.sim_telemetry_file}.tmp'
                with open(tmp_p, 'w', encoding='utf-8') as tf:
                    json.dump(snap, tf)
                import os
                os.replace(tmp_p, args.sim_telemetry_file)
            except Exception:  # noqa: BLE001
                pass
        if wall >= next_heartbeat:
            for publisher, message in mode_publishers:
                publisher.publish(message)
            next_heartbeat = wall + 0.2
        if world.is_playing():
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
            for arm_obj, wcam in wrist_cams:
                wcam.step(arm_obj, world.current_time)
            for lidar in lidars:
                lidar.step(world.current_time)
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


if __name__ == '__main__':
    with ExitStack() as resources:
        resources.callback(simulation_app.close)
        main(resources)
