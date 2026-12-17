"""환경 · 로봇 · 품목 배치

0.5차: 우현 장면(맵 · 로봇 · 그래프가 이미 들어 있는 USD)을 그대로 연다 (spawn_from_config: false).
1차  : spawn_from_config: true → robots 의 clone_from 항목을 robot1 에서 복제한 장면(<원본>_spawn.usda)을 열어 4대 배치.
       복제 방식(A) 설명은 clone_spawn.py · 새 로봇 USD 로 처음부터 만드는 방식(B)은 graphs.py (2차).
"""
import os
import sys
from pathlib import Path

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, str(Path(HERE).parent))


def load_config(tray_profile=None):
    from shop_config import apply_tray_profile, config, load_common, load_robot_instances

    print(f'[Isaac] Common config: {config.directory}', flush=True)

    with open(os.path.join(HERE, 'sim_config.yaml'), encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    cfg.update(load_common('manipulation/skills.yaml'))
    motion_cfg = load_common('manipulation/motion.yaml')
    cfg['motion'] = motion_cfg
    sim_rates = motion_cfg.get('simulation') or {}
    for k_hz in ('physics_hz', 'rendering_hz'):
        if k_hz in sim_rates and k_hz not in cfg:
            cfg[k_hz] = sim_rates[k_hz]
    g_hw = motion_cfg.get('gripper_2f140') or {}
    if g_hw and isinstance(cfg.get('unified_env'), dict):
        rh = cfg['unified_env'].setdefault('robot_hardware', {})
        for k_g in ('pad_cap', 'cap_layer_m', 'cap_taper_m', 'pad_mu', 'pad_torsion_m', 'finger_max_force'):
            if k_g in g_hw:
                rh[k_g] = g_hw[k_g]
    cfg['robots'] = load_robot_instances()
    return apply_tray_profile(cfg, tray_profile)


def select_robots(cfg, selection):
    """Select the named robots and check that each clone source is available."""
    if selection is None:
        return
    names = [name.strip() for name in selection.split(',') if name.strip()]
    selected = set(names)
    if len(names) != len(selected):
        raise ValueError(f'--robots: 중복 로봇 ID: {selection}')
    available = {r['name'] for r in cfg.get('robots', [])}
    if not selected or selected - available:
        raise ValueError(f'--robots: YAML에 없는 로봇 또는 빈 목록: {selection}')
    robots = [r for r in cfg['robots'] if r['name'] in selected]
    if cfg.get('spawn_from_config', False):
        for r in robots:
            source = r.get('clone_from')
            if source and source not in selected:
                raise ValueError(f'{r["name"]}: --robots에 원본 {source}도 포함해야 합니다')
    cfg['robots'] = robots


def active_robot_configs(cfg, stage):
    """Resolve the active list before creating arm links or building graphs."""
    active = []
    for robot in cfg.get('robots', []):
        name = robot['name']
        if not cfg.get('spawn_from_config', False) and robot.get('clone_from') and not robot.get('prim'):
            print(f'[spawn] warning: {name} 건너뜀 · 복제 비활성화', flush=True)
            continue
        keys = ('prim', 'tcp_prim')
        if robot.get('graph') and not cfg.get('build_graphs', False):
            keys += ('graph',)
        invalid = []
        for key in keys:
            path = robot.get(key)
            prim = stage.GetPrimAtPath(path) if isinstance(path, str) and path.startswith('/') else None
            if not prim or not prim.IsActive():
                invalid.append(f'{key}={path!r}')
        if invalid:
            print(f'[spawn] error: {name} 비활성화 · 유효한 prim이 필요합니다 ({", ".join(invalid)})', flush=True)
            continue
        active.append(robot)
    return active


def spawn_world(cfg):
    from pxr import Usd
    from simulation.core.world_factory import create_world
    from isaacsim.core.utils.stage import get_current_stage, open_stage

    from shop_config import asset_path, scene_path

    if cfg.get('env_usd') or cfg.get('env_asset'):
        base_scene = path = str(scene_path(cfg))
        if not os.path.isfile(path):
            raise FileNotFoundError(f'공유 장면 USD가 없습니다: {path}')
        ucfg = cfg.get('unified_env') or {}
        if ucfg.get('enabled', False):
            from unified_env import ensure_front_arm_usd
            path = ensure_front_arm_usd(path, arm_forward=float(ucfg['arm_forward_m']), versioned=True)
        if cfg.get('spawn_from_config', False):
            from clone_spawn import build_spawn_scene
            path = build_spawn_scene(path, cfg)      # robot1 → robot2~N 복제 (장면 열기 전에 파일로)
        if not open_stage(path):
            raise RuntimeError(f'장면 USD를 열 수 없습니다: {path}')
        # The EKF owns odom -> base_link. Disable that one publisher in older
        # copies of the shared scene as well, while keeping odom and laser TF.
        stage = get_current_stage()
        if 'standalone_spawn' in cfg:
            import math
            from pxr import Gf, UsdGeom
            from arm_link import robot_base_path
            from clone_spawn import _spawn_matrix

            robot, = cfg['robots']
            root = UsdGeom.Xformable(stage.GetPrimAtPath(robot['prim']))
            if not root:
                raise ValueError('standalone robot prim is missing')
            base = stage.GetPrimAtPath(robot_base_path(robot, stage))
            if not base or not base.IsValid():
                raise ValueError('standalone robot base prim is missing')
            base_world = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(0)
            position = base_world.ExtractTranslation()
            forward = base_world.TransformDir(Gf.Vec3d(1, 0, 0))
            start = _spawn_matrix((position[0], position[1], math.atan2(forward[1], forward[0])))
            destination = _spawn_matrix(cfg['standalone_spawn'])
            transform = root.GetLocalTransformation() * start.GetInverse() * destination
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                root.MakeMatrixXform().Set(transform)
        if cfg.get('tool_layout', {}).get('enabled', False):
            from tool_setup import spawn_tool_layout
            spawn_tool_layout(stage, cfg['tool_layout'])
        if cfg.get('physics_lidar'):
            from pxr import Sdf
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                for robot in cfg.get('robots', []):
                    graph = robot.get('graph')
                    if graph:
                        for node in ('Scan', 'LidarRender'):
                            prim = stage.GetPrimAtPath(f'{graph}/{node}')
                            if prim and prim.IsActive():
                                prim.CreateAttribute('inputs:enabled', Sdf.ValueTypeNames.Bool, custom=False).Set(False)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for robot in cfg.get('robots', []):
                if robot.get('graph'):
                    odom_tf = stage.GetPrimAtPath(f'{robot["graph"]}/OdomTF')
                    if odom_tf and odom_tf.IsActive():
                        odom_tf.SetActive(False)
        print(f'[spawn] 장면 열기: {path}')
    active = active_robot_configs(cfg, get_current_stage())
    if cfg.get('spawn_from_config', False) or cfg.get('require_selected_robots', False):
        missing = [robot['name'] for robot in cfg['robots'] if robot not in active]
        if missing:
            raise RuntimeError(f'[spawn] 요청한 로봇의 Prim 또는 그래프를 열 수 없습니다: {missing}')
    cfg['robots'] = active
    if active and cfg.get('env_asset') and not cfg.get('env_usd') and (cfg.get('unified_env') or {}).get('enabled', False):
        from nav_camera import restore_front_d455

        source = next(robot for robot in active if not robot.get('clone_from'))
        stage = get_current_stage()
        for robot in active:
            restore_front_d455(stage, robot, base_scene, source['prim'])
    if 'standalone_spawn' in cfg:
        stage = get_current_stage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            graph_path = active[0].get('graph')
            if graph_path:
                graph = stage.GetPrimAtPath(graph_path)
                if graph:
                    if cfg.get('standalone_toolbox_drive'):
                        laser_tf = stage.GetPrimAtPath(f'{graph_path}/LaserTF')
                        frame = laser_tf.GetAttribute('inputs:childFrameId').Get() if laser_tf else None
                        if not frame:
                            raise ValueError('Standalone tooling requires the authored LaserTF frame')
                        active[0]['standalone_laser_frame'] = frame
                    graph.SetActive(False)
    if (cfg.get('unified_env') or {}).get('enabled', False):
        from unified_env import setup_unified_scene
        setup_unified_scene(get_current_stage(), cfg)          # #43 통일 하드웨어 · 공구함 · 베이스 트레이 · 범퍼 거치대
    if cfg.get('environment') == 'unified':
        from unified_env import setup_trial_payloads
        setup_trial_payloads(get_current_stage(), cfg)         # main #45 시험 품목 (opt-in)
    if (cfg.get('shop_design') or {}).get('enabled', True):
        stage = get_current_stage()
        from shop_design import apply_design_layer
        apply_design_layer(stage, str(asset_path('shop_design')))
        vehicle = (cfg.get('equipment') or {}).get('car_1')
        if vehicle:
            try:
                from equipment_link import read_vehicle_route_data
                from vehicle_guides import add_vehicle_guides

                route_data = read_vehicle_route_data(vehicle, stage)
                cfg['vehicle_guide_route_data'] = route_data
                add_vehicle_guides(stage, route_data)
            except Exception as exc:
                print(f'[spawn] 차량 바닥 유도선 표시 생략: {exc}')
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            from tray_setup import set_tray_surface_height
            set_tray_surface_height(stage, cfg.get('tray_surface_height', 0.45))
        from customer_setup import add_customer
        add_customer(stage, cfg.get('customer', {}))
    if cfg.get('worker_tablet'):
        from worker_motion import restore_tablet_pose
        restore_tablet_pose(get_current_stage(), cfg['worker_tablet'])
    from simulation.core.physics_config import simulation_rates

    physics_hz, rendering_hz = simulation_rates(cfg)
    return create_world(rendering_hz, physics_hz=physics_hz)
