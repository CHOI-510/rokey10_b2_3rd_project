"""Isaac 쪽에서 공용 설정(repair_common/config)을 읽는 창구. ROS 패키지를 import 하지 않고 파일을 직접 읽는다.

에셋 경로 · 크기는 asset_path() · size_m(), 장소 좌표는 location() 만 쓴다. 코드에 경로나 좌표를 다시 적지 않는다.
"""
import importlib.util
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
COMMON = REPO_ROOT / 'repair_common'

_spec = importlib.util.spec_from_file_location('shop_assets', COMMON / 'repair_common' / 'assets.py')
_assets = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_assets)

load_assets, asset, asset_path, size_m = _assets.load_assets, _assets.asset, _assets.asset_path, _assets.size_m


def load_locations() -> dict:
    return yaml.safe_load((COMMON / 'config' / 'locations.yaml').read_text(encoding='utf-8'))['locations']


def location(name: str) -> tuple:
    """(x, y, yaw)"""
    p = load_locations()[name]
    return float(p['x']), float(p['y']), float(p['yaw'])


def with_asset(spec: dict) -> dict:
    """설정 항목의 asset: 이름 → usd 경로 · 질량 · 크기를 채운다 (항목에 직접 적은 값이 있으면 그 값이 우선)."""
    if 'asset' not in spec:
        return spec
    a = asset(spec['asset'])
    out = {'usd': str(asset_path(spec['asset'])), 'fallback_size': a['size_m'],
           'asset_required': not a.get('external')}
    for k in ('mass_kg', 'yup_to_zup', 'target_max_len'):
        if k in a:
            out[k] = a[k]
    return {**out, **spec}
