"""Verify live control startup closes an interrupted task in a private DB copy."""

import argparse
from contextlib import closing
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('completed_test_db', type=Path)
    args = parser.parse_args()
    run = Path(os.environ['EXPERIMENT_RUN_DIR']).resolve()
    dest = run / 'restart.sqlite'
    if dest.exists():
        raise FileExistsError(dest)
    with closing(sqlite3.connect(args.completed_test_db.resolve().as_uri() + '?mode=ro', uri=True)) as old:
        with closing(sqlite3.connect(dest)) as db:
            old.backup(db)
            expected = dict(db.execute('select task_id,state from tasks'))
            assert expected and set(expected.values()) <= {'SUCCESS', 'FAILED', 'CANCELED'}, expected
            with db:
                db.execute("""insert into tasks
                    (task_id,seq,workplace,items,robots,state,requested_at)
                    values ('T900',900,'lift_1','[]','[]','WORKING',?)""", (time.time(),))
    with (run / 'logs' / 'control-restart.log').open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'repair_bringup', 'pc_b.launch.py',
                                    'gui:=false', f'db_path:={dest}'],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 15
            with closing(sqlite3.connect(dest.as_uri() + '?mode=ro', uri=True)) as db:
                while time.monotonic() < deadline and process.poll() is None:
                    recovered = db.execute(
                        "select state,finished_at,note from tasks where task_id='T900'").fetchone()
                    if recovered[0] != 'WORKING':
                        break
                    time.sleep(0.1)
                else:
                    raise AssertionError('startup failed to close seeded task')
                assert recovered[0] == 'CANCELED' and recovered[1] is not None, recovered
                assert dict(db.execute("select task_id,state from tasks where task_id!='T900'")) == expected
                print(f'Restart marked T900 {recovered[0]}: {recovered[2]}; preserved {expected}')
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=15)


if __name__ == '__main__':
    main()
