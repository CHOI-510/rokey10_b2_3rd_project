"""Validate source configuration and optionally inspect USD composition."""
import argparse
import ast
import hashlib
from pathlib import Path
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'repair_common'))


def tracked():
    data = subprocess.check_output(['git', '-C', ROOT, 'ls-files', '-z'])
    return [ROOT / name for name in os.fsdecode(data).split('\0') if name and (ROOT / name).is_file()]


def check_usd(registry, sim):
    from pxr import Usd, UsdPhysics, UsdUtils

    scene = registry.resolve(sim['env_asset'])
    stage = Usd.Stage.Open(str(scene))
    if not stage:
        raise ValueError(f'Cannot compose {scene}')
    for robot in sim['robots']:
        if robot.get('clone_from') and not robot.get('prim'):
            continue
        root = stage.GetPrimAtPath(robot['prim'])
        if not root or not any(p.IsA(UsdPhysics.Joint) for p in Usd.PrimRange(root)):
            raise ValueError(f'{robot["name"]}: USD articulation joints missing')
    errors = []
    for name in ('repair_shop', 'shop_design', 'pedestal_gripper', 'pedestal_suction', 'car_lift'):
        path = registry.resolve(name)
        _, _, missing = UsdUtils.ComputeAllDependencies(str(path))
        for dependency in missing:
            if dependency.endswith('.mdl'):
                print(f'UNVERIFIED {name}: {dependency}')
            else:
                errors.append(f'{name}: unresolved {dependency}')
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--usd', action='store_true', help='Require OpenUSD and compose production USD')
    args = parser.parse_args()

    from repair_common.assets import AssetRegistry
    from repair_common.config_loader import ConfigLoader, ItemRegistry, LocationRegistry, RobotRegistry

    errors = []
    files = tracked()
    packages = {}
    for path in files:
        if path.relative_to(ROOT).parts[0] in ('experiments', 'extensions'):
            continue
        try:
            if path.suffix == '.py':
                ast.parse(path.read_bytes(), filename=str(path))
            if path.name == 'package.xml':
                package = ET.parse(path).findtext('name')
                if not package or package in packages:
                    errors.append(f'invalid or duplicate ROS package: {path.relative_to(ROOT)} ({package})')
                packages[package] = path.parent
        except (SyntaxError, ET.ParseError) as exc:
            errors.append(str(exc))
    for name, directory in packages.items():
        if (directory / 'setup.py').is_file() and not (directory / 'resource' / name).is_file():
            errors.append(f'{name}: ament resource index marker is absent')

    config = ConfigLoader()
    print(f'Common config: {config.directory}')
    robot_registry = RobotRegistry(config)
    robots = robot_registry.entries
    locations = LocationRegistry(config).entries
    inventory = ItemRegistry(config).entries
    assets = AssetRegistry(config.directory / 'assets.yaml')
    sim = ConfigLoader(ROOT / 'isaacpjt/repair_shop').load('sim_config.yaml')
    for name, robot in robots.items():
        if robot['home'] not in locations:
            errors.append(f'{name}: unknown home {robot["home"]}')
    for name, item in inventory.items():
        if item['location'] not in locations:
            errors.append(f'{name}: unknown stock location {item["location"]}')
    sim['robots'] = robot_registry.simulation_instances()
    for group in ('assets', 'scene_assets'):
        for name, data in assets.catalog[group].items():
            if data.get('external'):
                print(f'UNVERIFIED external asset {name}')
            elif data.get('file'):
                try:
                    path = assets.resolve(name)
                    expected = data.get("sha256")
                    with path.open("rb") as stream:
                        actual = hashlib.file_digest(stream, "sha256").hexdigest()
                    if actual != expected:
                        errors.append(f"{name}: asset hash differs from catalog")
                except (ValueError, FileNotFoundError) as exc:
                    errors.append(str(exc))
    domain = os.getenv('ROS_DOMAIN_ID', '136')
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        errors.append(f'invalid ROS_DOMAIN_ID: {domain}')
    profile = os.getenv('FASTRTPS_DEFAULT_PROFILES_FILE')
    if profile:
        try:
            ET.parse(Path(profile).expanduser())
        except (OSError, ET.ParseError) as exc:
            errors.append(f'DDS profile: {exc}')
    if args.usd:
        try:
            errors.extend(check_usd(assets, sim))
        except (ImportError, ValueError, RuntimeError) as exc:
            errors.append(f'USD composition: {exc}')
    else:
        print('NOT TESTED USD composition (use --usd with OpenUSD available)')
    sha = subprocess.check_output(['git', '-C', ROOT, 'rev-parse', 'HEAD'], text=True).strip()
    version = config.load('system.yaml')['config_version']
    print(f'{sha} config={version} packages={len(packages)} domain={domain}')
    for error in errors:
        print(f'FAIL {error}')
    if not errors:
        print('PASS source preflight')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
