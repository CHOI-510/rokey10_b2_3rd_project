#!/usr/bin/env python3
"""Source-tree entry point for the installed navigation odometry comparator."""
from pathlib import Path
import sys


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from repair_navigation.tools.odom_compare import *  # noqa: E402,F401,F403
from repair_navigation.tools.odom_compare import main  # noqa: E402


if __name__ == '__main__':
    raise SystemExit(main())
