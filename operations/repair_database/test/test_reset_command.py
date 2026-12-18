"""Offline reset preserves a recoverable pre-reset snapshot."""
import os
from pathlib import Path
import sqlite3
import subprocess
import sys

from repair_database.db import RepairDB

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / 'tools/simulation/reset_database.py'


def test_reset_requires_confirmation_and_creates_backup(tmp_path):
    path = tmp_path / 'sim.db'
    backup = tmp_path / 'backup.db'
    db = RepairDB(str(path))
    db.event('info', 'before reset')
    db.close()
    args = [sys.executable, str(SCRIPT), '--db', str(path), '--backup', str(backup)]
    assert subprocess.run(args, capture_output=True).returncode != 0
    assert not backup.exists()
    result = subprocess.run(args + ['--all-processes-stopped'], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    with sqlite3.connect(backup) as con:
        assert con.execute('SELECT message FROM events').fetchone()[0] == 'before reset'
    with sqlite3.connect(path) as con:
        assert con.execute('SELECT count(*) FROM events').fetchone()[0] == 0
        assert con.execute('SELECT count(*) FROM inventory').fetchone()[0] > 0
    assert os.stat(backup).st_mode & 0o077 == 0
    assert subprocess.run(args + ['--all-processes-stopped'], capture_output=True).returncode != 0


def test_reset_with_demo_inventory_restores_demo_counts(tmp_path):
    path = tmp_path / 'demo.db'
    backup = tmp_path / 'demo_backup.db'
    RepairDB(str(path)).close()
    result = subprocess.run(
        [sys.executable, str(SCRIPT), '--db', str(path), '--backup', str(backup),
         '--all-processes-stopped', '--demo-inventory'],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
    with sqlite3.connect(path) as con:
        counts = dict(con.execute('SELECT item, count FROM inventory').fetchall())
    assert counts['toolbox_A'] == 4
    assert counts['toolbox_B'] == 4
    assert counts['bulb_box'] == 20
    assert counts['engine_oil'] == 16
    assert counts['washer_fluid'] == 16
    assert counts['stock_box_s'] == 12
    assert counts['stock_box_l'] == 12
    assert counts['front_bumper'] == 3
