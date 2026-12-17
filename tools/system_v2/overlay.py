"""Reject mixed overlays before starting a System V2 system or live trial."""

import importlib.util
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix


def verify(root):
    build = Path(os.environ.get('REPAIR_BUILD_DIR', root / '.v2-build')).resolve()
    for package in ('repair_bringup', 'repair_common', 'repair_control', 'repair_interfaces',
                    'repair_manipulator', 'repair_navigation', 'repair_navigation_vision', 'repair_vision'):
        prefix = Path(get_package_prefix(package)).resolve()
        if not prefix.is_relative_to(build / 'install'):
            raise RuntimeError(f'{package}: overlay {prefix} differs from {build / "install"}')
        if package != 'repair_bringup':
            module = importlib.util.find_spec(package)
            origin = Path(module.origin).resolve() if module and module.origin else None
            if origin is None or not (origin.is_relative_to(root) or origin.is_relative_to(build)):
                raise RuntimeError(f'{package}: Python publisher would use {origin}')
