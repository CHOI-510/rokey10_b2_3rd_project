"""Isaac 쪽에서 공용 설정(repair_common/config)을 읽는 창구. ROS 패키지를 import 하지 않고 파일을 직접 읽는다.

에셋 경로 · 크기는 asset_path() · size_m(), 장소 좌표는 location() 만 쓴다. 코드에 경로나 좌표를 다시 적지 않는다.
"""
import importlib.util
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
COMMON = REPO_ROOT / 'repair_common'

_spec = importlib.util.spec_from_file_location('shop_assets', COMMON / 'repair_common' / 'assets.py')
_assets = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_assets)

load_assets, asset, size_m = _assets.load_assets, _assets.asset, _assets.size_m
asset_path = _assets.AssetRegistry().resolve


def scene_path(config):
    if config.get("env_usd"):
        return (Path(__file__).parent / config["env_usd"]).resolve()
    return asset_path(config["env_asset"])


_config_spec = importlib.util.spec_from_file_location(
    'shop_config_loader', COMMON / 'repair_common' / 'config_loader.py')
_config = importlib.util.module_from_spec(_config_spec)
_config_spec.loader.exec_module(_config)


def load_common(name):
    return _config.ConfigLoader(COMMON / 'config').load(name)


def robot_model():
    return load_common('robots/robot_models.yaml')['ur10e_mobile']


def apply_tray_profile(config, name=None):
    catalog = load_common('robots/trays.yaml')
    name = name or catalog['default']
    profile = catalog['profiles'][name]
    unified = config['unified_env']
    model = robot_model()
    unified['arm_forward_m'] = model['arm_forward_m']
    unified['robot_hardware']['arm_raise_m'] = model['arm_raise_m']
    unified['robot_hardware']['pedestal'] = profile['pedestal']
    if name == 'pocket':
        if not unified['enabled'] or config['grasp_mode'] != 'physics':
            raise ValueError('pocket tray requires unified physical hardware')
        if model['arm_raise_m'] != profile['arm_raise_m']:
            raise ValueError('configured arm mount does not match the baked pocket tray')
    config['tray_profile'] = name
    return config


def load_robot_instances():
    loader = _config.ConfigLoader(COMMON / 'config')
    return _config.RobotRegistry(loader).simulation_instances()


def load_locations() -> dict:
    return _config.LocationRegistry(_config.ConfigLoader(COMMON / 'config')).entries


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
