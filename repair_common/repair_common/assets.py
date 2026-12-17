"""물품 · 장비 에셋 목록(config/assets.yaml) 읽기. 파일 경로와 크기는 여기서만 얻는다.

ROS 없이 동작한다 (yaml · pathlib 만 사용) → Isaac 은 isaacpjt/repair_shop/shop_config.py 로 같은 파일을 읽는다.
"""
import os
from pathlib import Path

import yaml


def load_assets(path=None) -> dict:
    if path is None:
        from .config_loader import ConfigLoader

        return ConfigLoader().load('assets.yaml')
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def repo_root() -> Path:
    """저장소 루트. 소스 밖(설치된 패키지)에서 부르면 REPAIR_PROJECT_ROOT 가 필요하다."""
    env = os.environ.get('REPAIR_PROJECT_ROOT')
    return Path(os.path.expanduser(env)) if env else Path(__file__).resolve().parents[2]


def asset(name: str, catalog=None) -> dict:
    data = load_assets() if catalog is None else catalog
    items = {**data['assets'], **data.get('scene_assets', {})}
    if name not in items:
        raise KeyError(f'assets.yaml 에 없는 물품: {name} (등록된 것: {", ".join(sorted(items))})')
    return items[name]


def asset_path(name: str, catalog=None) -> Path:
    """USD 절대 경로. 저장소 파일이 없으면 다른 폴더를 찾지 않고 바로 실패한다."""
    catalog = load_assets() if catalog is None else catalog
    spec = asset(name, catalog)
    if not spec.get('file'):
        raise ValueError(f'{name}: USD 파일이 따로 없는 물품 (장면 안 prim: {spec.get("scene_prim")})')
    if spec.get('external'):
        ext = catalog['external'][spec['external']]
        return Path(os.path.expanduser(os.environ.get(ext['env'], ext['default']))) / spec['file']
    path = repo_root() / catalog['root'] / spec['file']
    if not path.is_file():
        raise FileNotFoundError(f'{name}: {path} 없음 (git pull 했는지 확인)')
    return path


def size_m(name: str, catalog=None) -> tuple:
    return tuple(float(v) for v in asset(name, catalog)['size_m'])


class AssetRegistry:
    """Snapshot of catalog metadata shared by ROS and Isaac callers."""

    def __init__(self, config_path=None):
        self.catalog = load_assets(config_path)

    def spec(self, name):
        return asset(name, self.catalog)

    def resolve(self, name):
        return asset_path(name, self.catalog)
