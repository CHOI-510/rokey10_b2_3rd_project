#!/usr/bin/env python3
"""Offline simulation DB reset. Stop all ROS/Isaac writers before running."""
import argparse
import os
from pathlib import Path
import sqlite3
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'operations/repair_database'), str(ROOT / 'repair_common')]
from repair_common.config_loader import demo_inventory_config, load_inventory  # noqa: E402
from repair_database.db import RepairDB  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--db', required=True, help='stopped simulation database path')
    parser.add_argument('--backup', required=True, help='new backup file; never overwritten')
    parser.add_argument('--all-processes-stopped', action='store_true',
                        help='confirm all Isaac, ROS and RMF processes are stopped')
    parser.add_argument('--demo-inventory', action='store_true',
                        help='seed initial counts from the demo: section of inventory.yaml')
    args = parser.parse_args(argv)
    if not args.all_processes_stopped:
        parser.error('stop all processes before confirming --all-processes-stopped')
    db_path = Path(args.db).expanduser().resolve()
    backup_path = Path(args.backup).expanduser().absolute()
    if not db_path.is_file():
        parser.error(f'database does not exist: {db_path}')
    # SQLite backup copies WAL contents as well. Never replace a previous backup.
    fd = os.open(backup_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    os.close(fd)
    try:
        source = sqlite3.connect(f'{db_path.as_uri()}?mode=ro', uri=True)
        try:
            dest = sqlite3.connect(str(backup_path))
            try:
                source.backup(dest)
            finally:
                dest.close()
        finally:
            source.close()
    except Exception:
        backup_path.unlink(missing_ok=True)
        raise
    db = RepairDB(str(db_path))
    try:
        db.reset_simulation_records(demo_inventory_config() if args.demo_inventory else load_inventory())
    finally:
        db.close()
    print(f'백업: {backup_path}\n시뮬레이션 기록과 재고 초기화 완료: {db_path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
