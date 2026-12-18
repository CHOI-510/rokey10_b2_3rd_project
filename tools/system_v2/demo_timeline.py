"""Own the single-host demo process lifecycle across Isaac Timeline generations."""

import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import tempfile
import time


def _stop(process):
    if process is None:
        return
    # Stop the ROS launcher and its children before the offline DB command.
    # The Isaac wrapper also forwards SIGTERM to its vendor process group.
    for sig, timeout in ((signal.SIGTERM, 12), (signal.SIGKILL, 4)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.wait(timeout=timeout)
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.05)
    raise RuntimeError(f'process group {process.pid} did not stop')


def run(argv, root):
    from repair_common.config_loader import demo_inventory_config
    from repair_database.db import RepairDB

    directory = Path(tempfile.mkdtemp(prefix='repair-timeline-demo-'))
    database = directory / 'demo.db'
    status = directory / 'status'

    def report(message):
        status.write_text(message + '\n', encoding='utf-8')
        print(f'[demo reset] {message}', flush=True)

    def terminate(_signum, _frame):
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGTERM, terminate)

    def launch(extra, session):
        return subprocess.Popen(
            [*argv, f'db_path:={database}', *extra], start_new_session=True,
            env={**os.environ, 'REPAIR_DEMO_SESSION': str(session)},
        )

    try:
        db = RepairDB(str(database))
        try:
            db.reset_simulation_records(demo_inventory_config())
        finally:
            db.close()
        report(f'Waiting for Timeline Play · demo database: {database}')
        autoplay_gen0 = 'play_on_start:=true' in argv
        generation = 0
        while True:
            session = directory / str(generation)
            session.mkdir()
            isaac = ros = None
            try:
                autoplay = generation > 0 or autoplay_gen0
                isaac = launch(['demo_isaac_only:=true', f'demo_autoplay:={str(autoplay).lower()}'], session)
                ready_deadline = None
                stop_reported = False
                while True:
                    if (session / 'stopped').exists():
                        if ros is not None:
                            _stop(ros)
                            ros = None
                        if not stop_reported:
                            report('Stopped · press Play to reset the demo')
                            stop_reported = True
                            ready_deadline = None
                        if (session / 'restart').exists():
                            break
                    elif ros is None and (session / 'playing').exists():
                        report('Starting ROS, control, GUI and Web · waiting for Ready')
                        ros = launch(['isaac:=false'], session)
                        ready_deadline = time.monotonic() + 240
                    if isaac.poll() is not None:
                        if (session / 'restart').exists() and (session / 'stopped').exists():
                            break
                        raise RuntimeError(f'Isaac launcher exited ({isaac.returncode})')
                    if ros is not None and ros.poll() is not None:
                        raise RuntimeError(f'ROS launcher exited ({ros.returncode})')
                    if ready_deadline is not None:
                        if (session / 'ready').exists():
                            report('Ready')
                            ready_deadline = None
                        elif time.monotonic() >= ready_deadline:
                            raise RuntimeError('control readiness deadline exceeded')
                    time.sleep(0.05)
            finally:
                # Close request admission before terminating either process tree.
                (session / 'stopped').touch()
                try:
                    _stop(ros)
                finally:
                    _stop(isaac)
            report('Resetting demo DB and rebuilding Isaac/ROS state')
            subprocess.run(
                ['python3', str(root / 'tools/simulation/reset_database.py'),
                 '--db', str(database), '--backup', str(directory / f'before-{generation}.db'),
                 '--all-processes-stopped', '--demo-inventory'], check=True, timeout=30,
            )
            generation += 1
    except KeyboardInterrupt:
        report('Demo closed')
        return 130
    except (OSError, RuntimeError, sqlite3.Error, subprocess.SubprocessError) as exc:
        report(f'FAILED · {exc}')
        return 1
    finally:
        signal.signal(signal.SIGTERM, previous)
