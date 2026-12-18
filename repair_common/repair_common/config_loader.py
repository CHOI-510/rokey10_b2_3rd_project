"""config/*.yaml 읽기.

REPAIR_CONFIG_DIR, 실행 저장소의 소스 설정, 설치 share 순으로 읽는다.
"""
import os
from pathlib import Path

import yaml


def _config_dir() -> str:
    env = os.environ.get('REPAIR_CONFIG_DIR')
    if env:
        return str(Path(env).expanduser().resolve())
    repo = os.environ.get('REPAIR_REPO') or os.environ.get('REPAIR_PROJECT_ROOT')
    if repo:
        return str((Path(repo).expanduser() / 'repair_common/config').resolve())
    source = Path(__file__).resolve().parents[1] / 'config'
    if (source / 'system.yaml').is_file():
        return str(source.resolve())
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    except ImportError:
        if source.is_dir():
            return str(source)
        raise
    try:
        return os.path.join(get_package_share_directory('repair_common'), 'config')
    except PackageNotFoundError:
        if source.is_dir():
            return str(source)
        raise


class ConfigLoader:
    """Load required YAML mappings from the configured source or ROS share."""

    def __init__(self, directory=None):
        self.directory = Path(directory if directory is not None else _config_dir())

    def load(self, name: str) -> dict:
        path = self.directory / name
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
        if not isinstance(data, dict):
            raise ValueError(f'{path}: YAML mapping required')
        return data


class RobotRegistry:
    def __init__(self, loader):
        self.loader = loader
        self.entries = loader.load('robots.yaml')['robots']


    def simulation_instances(self):
        loader = self.loader
        bindings = loader.load('robots/robot_instances.yaml')['instances']
        locations = LocationRegistry(loader).entries
        if set(bindings) != set(self.entries):
            raise ValueError('Isaac instance bindings and ROS robot IDs differ')
        return [
            dict(bindings[name], name=name, hardware=robot['hardware'],
                 spawn=[locations[robot['home']][axis] for axis in ('x', 'y', 'yaw')])
            for name, robot in self.entries.items()
        ]


class ItemRegistry:
    def __init__(self, loader):
        self.entries = loader.load('inventory.yaml')['inventory']


class LocationRegistry:
    def __init__(self, loader):
        self.entries = loader.load('locations.yaml')['locations']


def _load(name: str) -> dict:
    return ConfigLoader().load(name)


def load_locations() -> dict:
    """locations / workplaces / items"""
    return _load('locations.yaml')


def load_robots() -> dict:
    """robots / battery"""
    return _load('robots.yaml')


def load_inventory() -> dict:
    """inventory"""
    return _load('inventory.yaml')


def load_demo_inventory() -> dict:
    """Use the configured demo counts with ordinary metadata and defaults."""
    config = load_inventory()
    inventory = config['inventory']
    demo = config['demo']
    return {'inventory': {item: {**entry, **demo.get(item, {})}
                          for item, entry in inventory.items()}}


def load_equipment() -> dict:
    """equipment (리프트 · 차량 수동 조작)"""
    return _load('equipment.yaml')


def load_cctv() -> dict:
    """Isaac CCTV camera placement and image topic configuration."""
    return _load('cctv.yaml')


def location_xyyaw(locs: dict, name: str):
    d = locs['locations'][name]
    return float(d['x']), float(d['y']), float(d['yaw'])


def load_capabilities() -> dict:
    """capabilities.yaml (실행부 준비 여부)"""
    return _load('capabilities.yaml')


def load_task_types() -> dict:
    """task_types.yaml (작업 유형 · 명령)"""
    return _load('task_types.yaml')


def active_robot_ids(robots_cfg: dict) -> list:
    """기본 가동 로봇 (robots.yaml active · 없으면 전부)."""
    return list(robots_cfg.get('active') or robots_cfg['robots'])


def load_cooperative_policy() -> dict:
    """cooperative_policy.yaml (RMF · 협동 stage · route_zones)"""
    return _load('cooperative_policy.yaml')


def load_timing(profile: str | None = None) -> dict:
    """timing.yaml 에서 실행 프로파일(realtime / gui_60hz)에 맞는 타임아웃 · 신선도 설정을 읽는다."""
    data = _load('timing.yaml')
    selected = profile or os.environ.get('REPAIR_TIMING_PROFILE', '').strip() or data['default_profile']
    profiles = data['profiles']
    if selected not in profiles:
        raise ValueError(f'Unknown timing profile {selected!r}; expected one of {sorted(profiles)}')
    return profiles[selected]


def bumper_route_zones(policy, locations, pickup, receiving, *, workplace=None):
    """Check the operational bumper route before reserving, driving or locking arms."""
    supply = policy['cooperative']['tasks']['BUMPER_SUPPLY']
    destinations = {target: workplace for workplace, target in supply['receiving'].items()}
    if pickup != supply['pickup'] or pickup not in locations['locations']:
        raise ValueError(f'미등록 범퍼 픽업 지점: {pickup}')
    if receiving not in destinations or receiving not in locations['locations']:
        raise ValueError(f'미등록 범퍼 수령 지점: {receiving}')
    if workplace is not None and destinations[receiving] != workplace:
        raise ValueError(f'범퍼 수령 지점이 작업장과 다름: {workplace} → {receiving}')
    zones = supply['route_zones'].get(destinations[receiving])
    if not zones or not all(zone in locations['zones'] for zone in zones):
        raise ValueError(f'범퍼 운반 잠금 구역 미검증: {receiving}')
    return list(zones)
