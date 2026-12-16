"""config/*.yaml 읽기.

기본은 설치된 share/repair_common/config 를 읽는다.
환경변수 REPAIR_CONFIG_DIR 를 주면 그 폴더를 먼저 본다 (빌드 없이 좌표 바꿔보기용).
--symlink-install 로 빌드했다면 src 의 yaml 을 고치는 것만으로 반영된다.
"""
import os
from pathlib import Path

import yaml


def _config_dir() -> str:
    env = os.environ.get('REPAIR_CONFIG_DIR')
    if env:
        return env
    source = Path(__file__).resolve().parents[1] / 'config'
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
