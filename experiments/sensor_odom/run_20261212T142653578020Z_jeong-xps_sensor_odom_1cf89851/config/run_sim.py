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

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description='Run the Isaac repair shop scene')
parser.add_argument('--headless', action='store_true', help='Run without opening the Isaac GUI')
parser.add_argument('--robots', help='Comma-separated robot names from sim_config.yaml')
parser.add_argument('--physics-lidar', action='store_true',
                    help='Use PhysX planar scans with the USD scene delegate')
parser.add_argument('--physics-lidar-noise-sigma', type=float, default=0.0,
                    help='Gaussian distance noise sigma in meters (PhysX lidar only; default: 0)')
args, kit_args = parser.parse_known_args()
if not (0.0 <= args.physics_lidar_noise_sigma < float('inf')):
    parser.error('--physics-lidar-noise-sigma must be finite and non-negative')
if args.physics_lidar_noise_sigma and not args.physics_lidar:
    parser.error('--physics-lidar-noise-sigma requires --physics-lidar')
if args.physics_lidar:
    kit_args.append('--/app/useFabricSceneDelegate=false')
simulation_app = SimulationApp({
    'headless': args.headless,
    'enable_motion_bvh': True,
    'extra_args': kit_args,
})

# SimulationApp 생성 이후에만 omni / isaacsim 모듈 import 가능
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension('isaacsim.ros2.bridge')
enable_extension('isaacsim.sensors.rtx')
simulation_app.update()                      # bridge 가 켜진 뒤에 rclpy import (arm_link)

import time  # noqa: E402

from arm_link import ArmLink, ArmTask, q_mul, q_rot, set_world_pose, world_pose  # noqa: E402
from arm_motion import ArmMotion  # noqa: E402
from graphs import build_robot_graph  # noqa: E402
from spawn import load_config, select_robots, spawn_world  # noqa: E402


class RobotArm:
    """로봇 1대의 팔 명령 처리 (명령 받기 → ArmTask 실행 → 팔 접기 → 결과 보내기).

    주행 중 팔이 몸체 밖으로 나가 있으면 Nav2 footprint 밖이라 부딪힌다.
    그래서 시작할 때와 pick / place 가 끝날 때마다 home(주행 자세)으로 접은 뒤 결과를 보낸다.
    잡은 공구는 동작이 없는 동안(주행 중)에도 매 프레임 그리퍼를 따라간다.
    """

    HOME_TIMEOUT = 20.0                   # pick_place_server 의 stop_timeout(25 s) 보다 짧게 유지

    def __init__(self, world, rcfg, cfg):
        self.link = ArmLink(rcfg['name'])
        self.motion = ArmMotion(world, rcfg, cfg)
        self.rcfg, self.cfg = rcfg, cfg
        self.attach = cfg.get('grasp_mode', 'attach') == 'attach'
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
            if self.home_deadline is None:
                self.home_deadline = time.monotonic() + self.HOME_TIMEOUT
            r = self.motion.home()
            self._follow()
            if r == 'running' and time.monotonic() < self.home_deadline:
                self._busy()
                return
            if r != 'done':
                print(f'[run_sim] {self.rcfg["name"]} 팔 접기 {r} (timeout 또는 fail)', flush=True)
                if self.pending and self.pending[2] == 'stopped':
                    # 정지 요청은 '접힌 것까지' 확인돼야 stopped. 못 접었으면 주행하면 안 되므로 따로 알림
                    self.pending = (self.pending[0], False, 'stop_home_failed')
            self.homing = False
            if self.pending:
                self.link.reply(*self.pending)
                self.pending = None
            return
        if self.task is None:
            self._follow()
            cmd = self.link.take()
            if cmd:
                cid, op, arg = cmd
                if self.link.stop_requested(cid):       # 기다리는 동안 중단됨 → 움직이지 않고 응답
                    self.link.reply(cid, False, 'stopped')
                    return
                self.task = ArmTask(cid, op, arg, self.motion, self.rcfg, self.cfg, self.held)
            return
        if self.link.stop_requested(self.task.cid):     # 관제 취소 · 비상정지 → 지금 동작 버리고 접은 뒤 응답
            self.pending = (self.task.cid, False, 'stopped')
            self.task = None
            self._start_home()
            return
        self.task.step()
        if self.task.done:
            self.pending = (self.task.cid, self.task.ok, self.task.reason)
            self.task = None
            self._start_home()
        else:
            self._busy()


def main():
    cfg = load_config()
    try:
        select_robots(cfg, args.robots)
    except ValueError as exc:
        parser.error(str(exc))
    cfg['physics_lidar'] = args.physics_lidar
    world = spawn_world(cfg)                 # 환경 · 로봇 · 품목 (spawn_from_config: false 면 env_usd 만)
    equip_cfg = {}
    if cfg.get('equipment'):                 # 리프트 등 장비는 Play 전에 장면에 불러온다 (equipment_link · lift_setup)
        from equipment_link import spawn_equipment
        equip_cfg = spawn_equipment(cfg['equipment'])
    if cfg.get('build_graphs', False):
        for robot in cfg['robots']:
            build_robot_graph(robot, cfg)    # 로봇별 ROS2 Bridge OmniGraph (namespace 적용)
    world.reset()
    arms = [RobotArm(world, r, cfg) for r in cfg['robots']]
    lidars = []
    if args.physics_lidar:
        import omni.usd
        from physics_lidar import PhysicsLidar
        stage = omni.usd.get_context().get_stage()
        for arm in arms:
            try:
                lidars.append(PhysicsLidar(arm.link.node, stage, arm.rcfg,
                                           noise_sigma=args.physics_lidar_noise_sigma))
            except (KeyError, ValueError) as exc:
                print(f'[run_sim] {arm.rcfg["name"]} PhysX scan 비활성화: {exc}', flush=True)
    equipment = []
    if equip_cfg:                            # 리프트 · 지게차 · 차량 명령 수신 (/<장비>/equip_cmd)
        from equipment_link import EquipmentRunner
        equipment = [EquipmentRunner(eid, ec) for eid, ec in equip_cfg.items()]
    print(f'[run_sim] 로봇 {[r["name"] for r in cfg["robots"]]} · grasp_mode={cfg.get("grasp_mode", "attach")}')

    while simulation_app.is_running():
        world.step(render=True)
        if world.is_playing():
            for a in arms:
                a.step()
            for lidar in lidars:
                lidar.step(world.current_time)
        sim_time = world.current_time if world.is_playing() else None
        for e in equipment:
            e.step(sim_time)

    for a in arms + equipment:
        a.link.close()
    simulation_app.close()


if __name__ == '__main__':
    main()
