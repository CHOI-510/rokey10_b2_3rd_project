"""config/*.yaml 읽기.

기본은 설치된 share/repair_common/config 를 읽는다.
환경변수 REPAIR_CONFIG_DIR 를 주면 그 폴더를 먼저 본다 (빌드 없이 좌표 바꿔보기용).
--symlink-install 로 빌드했다면 src 의 yaml 을 고치는 것만으로 반영된다.
"""
import os

import yaml


def _config_dir() -> str:
    env = os.environ.get('REPAIR_CONFIG_DIR')
    if env:
        return env
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('repair_common'), 'config')


def _load(name: str) -> dict:
    with open(os.path.join(_config_dir(), name), encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def load_locations() -> dict:
    """locations / workplaces / items"""
    return _load('locations.yaml')


def load_rmf_policy() -> dict:
    return _load('rmf_policy.yaml')


def load_robots() -> dict:
    """robots / battery"""
    return _load('robots.yaml')


def load_inventory() -> dict:
    """inventory"""
    return _load('inventory.yaml')


def load_equipment() -> dict:
    """equipment (리프트 · 지게차 · 차량 수동 조작)"""
    return _load('equipment.yaml')


def location_xyyaw(locs: dict, name: str):
    d = locs['locations'][name]
    return float(d['x']), float(d['y']), float(d['yaw'])
