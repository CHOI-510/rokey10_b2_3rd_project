"""Isaac 쪽에서 공용 설정(repair_common/config)을 읽는 창구. ROS 패키지를 import 하지 않고 파일을 직접 읽는다.

에셋 경로 · 크기는 asset_path() · size_m(), 장소 좌표는 location() 만 쓴다. 코드에 경로나 좌표를 다시 적지 않는다.
"""
import importlib.util
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
COMMON = REPO_ROOT / 'repair_common'

def _load_module(name):
    spec = importlib.util.spec_from_file_location(f'shop_{name}', COMMON / 'repair_common' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_config = _load_module('config_loader')
_assets = _load_module('assets')
names = _load_module('names')
config = _config.ConfigLoader()
_assets_file = config.directory / 'assets.yaml'
_registry = _assets.AssetRegistry(_assets_file)
asset, asset_path = _registry.spec, _registry.resolve


def load_assets(path=None):
    return _assets.load_assets(path or _assets_file)


def size_m(name):
    return _assets.size_m(name, _registry.catalog)


def scene_path(config):
    if config.get("env_usd"):
        return (Path(__file__).parent / config["env_usd"]).resolve()
    return asset_path(config["env_asset"])


def load_common(name):
    data = config.load(name)
    if name == 'vision/streams.yaml':
        # Compatibility for the current Isaac forward-camera publisher.
        data['navigation']['image_suffix'] = names.NAV_CAM_RGB
    return data


def bumper_route_zones(pickup, receiving):
    return _config.bumper_route_zones(
        load_common('cooperative_policy.yaml'), load_common('locations.yaml'), pickup, receiving)


def robot_model():
    return load_common('robots/robot_models.yaml')['ur10e_mobile']


def load_motion() -> dict:
    return load_common('manipulation/motion.yaml')


def load_timing(profile=None) -> dict:
    return _config.load_timing(profile)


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
    return _config.RobotRegistry(config).simulation_instances()


def load_locations() -> dict:
    return _config.LocationRegistry(config).entries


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


def toolbox_slots():
    return _load_module('toolbox_slots').slot_specs(load_common('toolbox_slots.yaml'))


def resolve_toolbox_slot(item, slot_id):
    """Resolve the reserved instance before any scan, pick or return motion."""
    spec = toolbox_slots().get(slot_id)
    if spec is None or spec['item'] != item:
        raise ValueError(f'Invalid toolbox item/slot: {item!r}/{slot_id!r}')
    return spec
