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
import os
from contextlib import ExitStack
from importlib.util import find_spec
from pathlib import Path
from uuid import uuid4

import yaml

from spawn import load_config, select_robots

parser = argparse.ArgumentParser(description='Run the Isaac repair shop scene')
parser.add_argument('--grasp-mode', choices=('attach', 'physics'), help='Select the arm backend')
parser.add_argument('--pr40-config', type=Path, help='Opt into the #40 validation backend')
parser.add_argument('--pr40-output', type=Path, help='Directory for #40 per-request diagnostics')
parser.add_argument('--headless', action='store_true', help='Run without opening the Isaac GUI')
parser.add_argument('--robots', help='Comma-separated robot names from sim_config.yaml')
parser.add_argument('--navigation-robots',
                    help='Comma-separated subset of spawned robots with navigation enabled')
parser.add_argument('--sensor-odom', action='store_true',
                    help='Use Isaac wheel and IMU inputs with ROS sensor_odom:=true')
parser.add_argument('--sensor-config', help='YAML mapping robot names to verified SensorInput arguments')
parser.add_argument('--physics-lidar', action='store_true',
                    help='Use PhysX planar scans with the USD scene delegate')
parser.add_argument('--physics-lidar-noise-sigma', type=float, default=0.0,
                    help='Gaussian distance noise sigma in meters (PhysX lidar only; default: 0)')
parser.add_argument('--play-on-start', action='store_true',
                    help='Start the timeline after scene initialization (automated validation)')
args, kit_args = parser.parse_known_args()
if not (0.0 <= args.physics_lidar_noise_sigma < float('inf')):
    parser.error('--physics-lidar-noise-sigma must be finite and non-negative')
if args.physics_lidar_noise_sigma and not args.physics_lidar:
    parser.error('--physics-lidar-noise-sigma requires --physics-lidar')
if args.physics_lidar:
    kit_args.append('--/app/useFabricSceneDelegate=false')
cfg = load_config()
try:
    select_robots(cfg, args.robots)
except ValueError as exc:
    parser.error(str(exc))
if args.grasp_mode:
    cfg['grasp_mode'] = args.grasp_mode
if cfg.get('grasp_mode', 'attach') not in ('attach', 'physics'):
    parser.error('grasp_mode must be attach or physics')
pr40_cases = {}
if args.pr40_config:
    from validation.pr40_config import BASE_CONFIG, load_cases, read_yaml

    if args.grasp_mode != 'physics' or args.robots is None or args.pr40_output is None:
        parser.error('--pr40-config requires --grasp-mode physics, --robots and --pr40-output')
    try:
        cases = load_cases(args.pr40_config)
        pr40_cases = {robot['name']: cases[robot['name']] for robot in cfg['robots']}
        pr40_locations = read_yaml(BASE_CONFIG / 'locations.yaml')['locations']
        for case in pr40_cases.values():
            for key in ('source', 'destination'):
                pr40_locations[case[key]]
        cfg['env_usd'] = str(Path(os.environ['COBOT3_FRONT_ARM_USD']).expanduser().resolve(strict=True))
    except (OSError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.error(f'--pr40-config: {exc}')
elif cfg.get('grasp_mode') == 'physics' and len(cfg['robots']) != 1:
    parser.error('physics requires exactly one selected robot (--robots robot1)')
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
    'enable_motion_bvh': True,
    'extra_args': kit_args,
})

try:
    # SimulationApp 생성 이후에만 omni / isaacsim 모듈 import 가능
    from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

    enable_extension('isaacsim.ros2.bridge')
    enable_extension('isaacsim.sensors.rtx')
    simulation_app.update()                      # bridge 가 켜진 뒤에 rclpy import (arm_link)

    import time  # noqa: E402

    from arm_link import ArmLink, ArmTask, q_mul, q_rot, set_world_pose, world_pose  # noqa: E402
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

    HOME_TIMEOUT = 20.0                   # pick_place_server 의 stop_timeout(25 s) 보다 짧게 유지

    def __init__(self, world, rcfg, cfg, backend=None):
        self.link = ArmLink(rcfg['name'])
        self.backend = backend
        self.motion = backend.motion if backend else ArmMotion(world, rcfg, cfg)
        self.rcfg, self.cfg = rcfg, cfg
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
        self.task_type = ArmTask
        if not self.attach and backend is None:
            from physical_grasp import PhysicalGraspTask

            self.task_type = PhysicalGraspTask
        self.held = {}
        self.task = None
        self.pending = None
        self._start_home()

    def _start_home(self):
        self.homing = True
        self.home_deadline = None             # Play 후 첫 프레임부터 셈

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
        if self.homing:
            if self.pending and self.link.stop_requested(self.pending[0]):
                self.pending = (self.pending[0], False, 'stopped')
            if self.home_deadline is None:
                self.home_deadline = time.monotonic() + self.HOME_TIMEOUT
            r = self.motion.home()
            self._follow()
            if r == 'running' and time.monotonic() < self.home_deadline:
                self._busy()
                return
            if r != 'done':
                print(f'[run_sim] {self.rcfg["name"]} 팔 접기 {r} (timeout 또는 fail)', flush=True)
                if self.pending and (self.backend or self.pending[2] == 'stopped'):
                    # 정지 요청은 '접힌 것까지' 확인돼야 stopped. 못 접었으면 주행하면 안 되므로 따로 알림
                    self.pending = (self.pending[0], False, 'stop_home_failed')
            self.homing = False
            if self.pending:
                self.link.reply(*self.pending)
                self.pending = None
            return
        if self.task is None:
            if self.backend:
                self.backend.idle()
            self._follow()
            cmd = self.link.take()
            if cmd:
                cid, op, arg = cmd
                if self.link.stop_requested(cid):       # 기다리는 동안 중단됨 → 움직이지 않고 응답
                    self.link.reply(cid, False, 'stopped')
                    return
                if self.backend:
                    try:
                        self.task = self.backend.start(cid, op, arg)
                    except Exception as exc:
                        print(f'[pr40_grasp] {self.rcfg["name"]} {cid}: {exc}', flush=True)
                        self.pending = (cid, False, 'physics_error')
                        self._start_home()
                else:
                    self.task = self.task_type(cid, op, arg, self.motion, self.rcfg, self.cfg, self.held)
            return
        if self.link.stop_requested(self.task.cid):     # 관제 취소 · 비상정지 → 지금 동작 버리고 접은 뒤 응답
            self.pending = (self.task.cid, False, 'stopped')
            self._clear_task()
            self._start_home()
            return
        if self.attach:
            self.task.step()
        else:
            try:
                self.task.step()
            except Exception as exc:
                print(f'[physical_grasp] {self.rcfg["name"]}: {exc}', flush=True)
                self.task.done, self.task.ok, self.task.reason = True, False, 'physics_error'
        if self.task.done:
            self.pending = (self.task.cid, self.task.ok, self.task.reason)
            self._clear_task()
            if not self.attach and self.pending[1]:
                # Physical success already includes the required driving pose or folded arm.
                self.link.reply(*self.pending)
                self.pending = None
            else:
                self._start_home()
        else:
            self._busy()

    def _clear_task(self):
        if self.backend:
            try:
                self.task.close()
            except Exception as exc:
                print(f'[pr40_grasp] {self.rcfg["name"]} cleanup: {exc}', flush=True)
        self.task = None

    def close(self):
        if self.task is not None:
            self._clear_task()
        self.link.close()


def main(resources):
    cfg['physics_lidar'] = args.physics_lidar
    world = spawn_world(cfg)                 # 환경 · 로봇 · 품목 (spawn_from_config: false 면 env_usd 만)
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
    backends = {}
    if pr40_cases:
        from perception_bridge import PerceptionBackend

        for robot in cfg['robots']:
            backend = PerceptionBackend(world, robot, cfg, simulation_app, pr40_cases[robot['name']],
                                        pr40_locations, args.pr40_output)
            backend.prepare()
            backends[robot['name']] = backend
    elif cfg.get('grasp_mode') == 'physics':
        from isaacsim.core.utils.stage import get_current_stage
        from physical_grasp import setup_scene

        setup_scene(get_current_stage(), cfg['robots'][0], cfg)
    world.reset()
    for sensor in sensors:
        sensor.reset()

    arms = []
    for robot in cfg['robots']:
        backend = backends.get(robot['name'])
        if backend:
            backend.bind(resources)
            resources.callback(backend.close)
        arm = RobotArm(world, robot, cfg, backend)
        resources.callback(arm.close)
        arms.append(arm)
    from std_msgs.msg import String

    mode_publishers = []
    drive_session = uuid4().hex
    active_mode = 'sensor' if args.sensor_odom else 'ground_truth'
    for arm in arms:
        name = arm.rcfg['name']
        publisher = arm.link.node.create_publisher(String, f'/{name}/drive_mode', 1)
        mode = active_mode if name in navigation_robots else 'parked'
        mode_publishers.append((publisher, String(data=f'{mode}:{drive_session}')))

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
    if equip_cfg:                            # 리프트 · 지게차 · 차량 명령 수신 (/<장비>/equip_cmd)
        from equipment_link import EquipmentRunner
        for eid, ec in equip_cfg.items():
            runner = EquipmentRunner(eid, ec)
            resources.callback(runner.link.close)
            equipment.append(runner)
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
    while simulation_app.is_running():
        world.step(render=True)
        wall = time.monotonic()
        if wall >= next_heartbeat:
            for publisher, message in mode_publishers:
                publisher.publish(message)
            next_heartbeat = wall + 0.2
        if world.is_playing():
            for a in arms:
                a.step()
            for lidar in lidars:
                lidar.step(world.current_time)
        sim_time = world.current_time if world.is_playing() else None
        for e in equipment:
            e.step(sim_time)


if __name__ == '__main__':
    with ExitStack() as resources:
        resources.callback(simulation_app.close)
        main(resources)
