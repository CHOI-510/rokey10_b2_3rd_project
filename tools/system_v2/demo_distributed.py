"""Coordinate cold restarts on the existing GPU and operations launch hosts."""

import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import tempfile
import threading
import time
from uuid import uuid4

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool

from demo_timeline import _stop
from repair_common import names
from repair_common.demo_session import SessionLink
from repair_common.config_loader import load_demo_inventory
from repair_database.db import RepairDB


def _launch(argv, session, *extra):
    return subprocess.Popen(
        [*argv, *extra], start_new_session=True,
        env={**os.environ, 'REPAIR_DEMO_SESSION': str(session), 'REPAIR_DEMO_DISTRIBUTED': '1'},
    )


def _wait(link, epoch, expected, *, processes=(), timeout=240):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if all(link.get(role) == (epoch, phase) for role, phase in expected.items()):
            return
        for process in processes:
            if process.poll() is not None:
                raise RuntimeError('demo launcher exited while waiting for a session acknowledgement')
        time.sleep(0.05)
    raise RuntimeError(f'{epoch}: timed out waiting for {expected}')


def _gpu(argv, directory, link, report, *, separate_vision):
    # In layout two, vision starts and stops with the GPU ROS launcher.
    drained = {'vision': 'drained'} if separate_vision else {}
    prepared = {'ops': 'prepared', **drained}
    closed = {'ops': 'closed', **drained}
    generation = 0
    while True:
        epoch = uuid4().hex
        session = directory / str(generation)
        session.mkdir()
        isaac = ros = None
        try:
            link.send(epoch, 'waiting')
            isaac = _launch(argv, session, 'demo_isaac_only:=true',
                            f'demo_autoplay:={str(generation > 0).lower()}')
            report('GPU waiting for Play and managed peers')
            _wait(link, epoch, prepared, processes=(isaac,))
            while not (session / 'playing').exists():
                if isaac.poll() is not None:
                    raise RuntimeError('Isaac exited before Play')
                if any(link.get(role) != (epoch, phase) for role, phase in prepared.items()):
                    raise RuntimeError('managed peer disconnected before Play')
                time.sleep(0.05)
            if not (session / 'stopped').exists():
                ros = _launch(argv, session, 'isaac:=false')
                link.send(epoch, 'starting')
                deadline = time.monotonic() + 240
                running = False
                while not (session / 'stopped').exists():
                    if isaac.poll() is not None or ros.poll() is not None:
                        raise RuntimeError('GPU launcher exited')
                    if any(not (peer := link.get(role)) or peer[0] != epoch or peer[1] == 'failed'
                           for role in prepared):
                        raise RuntimeError('managed peer heartbeat lost')
                    if not running and (session / 'gpu_ready').exists():
                        running = True
                        link.send(epoch, 'running')
                    if not running and time.monotonic() >= deadline:
                        raise RuntimeError('GPU ROS readiness timed out')
                    time.sleep(0.05)
            link.send(epoch, 'stopped')
            report('Stopped · waiting for managed peers to quiesce')
            _wait(link, epoch, closed)
            _stop(ros)
            ros = None
            report('Press Play to restart')
            while not (session / 'restart').exists():
                if isaac.poll() is not None or any(
                        link.get(role) != (epoch, phase) for role, phase in closed.items()):
                    raise RuntimeError('host disconnected before restart')
                time.sleep(0.05)
            # Require the existing Isaac wrapper to finish before committing the reset.
            if isaac.wait(timeout=45) != 0:
                raise RuntimeError('Isaac did not close cleanly for reset')
        finally:
            try:
                _stop(ros)
            finally:
                _stop(isaac)
        link.send(epoch, 'reset')
        _wait(link, epoch, {'ops': 'reset_done', **drained})
        generation += 1


def _request_stop(estop):
    if not estop.service_is_ready():
        return
    pending = estop.call_async(SetBool.Request(data=True))
    deadline = time.monotonic() + 2
    while not pending.done() and time.monotonic() < deadline:
        time.sleep(0.05)


def _ops(argv, root, directory, link, estop, report, *, separate_vision):
    drained = {'vision': 'drained'} if separate_vision else {}
    database = directory / 'demo.db'
    db = RepairDB(str(database))
    try:
        db.load_inventory(load_demo_inventory())
    finally:
        db.close()
    report(f'Operations waiting for GPU · demo DB: {database}')
    previous = None
    while True:
        peer = link.get('gpu')
        if not peer or peer[0] == previous:
            if previous and (not peer or peer[1] == 'failed'):
                raise RuntimeError('GPU heartbeat lost after reset')
            time.sleep(0.05)
            continue
        epoch, phase = peer
        if phase != 'waiting':
            raise RuntimeError('GPU is already in a demo session; restart both managed hosts')
        session = directory / epoch
        session.mkdir()
        link.send(epoch, 'prepared')
        ros = None
        try:
            ready = False
            deadline = None
            while True:
                peer = link.get('gpu')
                if not peer or peer[0] != epoch or peer[1] == 'failed':
                    raise RuntimeError('GPU heartbeat lost')
                if peer[1] == 'stopped':
                    break
                if peer[1] == 'running':
                    if ros is None:
                        ros = _launch(argv, session, 'isaac:=false', f'db_path:={database}')
                        deadline = time.monotonic() + 240
                    if ros.poll() is not None:
                        raise RuntimeError('operations launcher exited')
                    vision_ready = not separate_vision or link.get('vision') == (epoch, 'ready')
                    if vision_ready and (session / 'ready').exists():
                        (session / 'admit').touch()
                        if not ready:
                            ready = True
                            report('Ready')
                            link.send(epoch, 'ready')
                    elif ready or time.monotonic() >= deadline:
                        raise RuntimeError('demo readiness lost')
                time.sleep(0.05)
        finally:
            (session / 'stopped').touch()
            if ros is not None:
                try:
                    _request_stop(estop)
                finally:
                    _stop(ros)
        link.send(epoch, 'closed')
        _wait(link, epoch, {'gpu': 'reset', **drained})
        report('Resetting the private demo database')
        subprocess.run(
            ['python3', str(root / 'tools/simulation/reset_database.py'),
             '--db', str(database), '--backup', str(directory / f'before-{epoch}.db'),
             '--all-processes-stopped', '--demo-inventory'], check=True, timeout=30,
        )
        link.send(epoch, 'reset_done')
        previous = epoch


def run(argv, root, host, *, separate_vision):
    role = 'gpu' if host == 'gpu_a' else 'ops'
    directory = Path(tempfile.mkdtemp(prefix=f'repair-demo-{role}-'))

    def report(message):
        (directory / 'status').write_text(message + '\n', encoding='utf-8')
        print(f'[demo {role}] {message}', flush=True)

    def terminate(_signum, _frame):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f'repair_demo_{role}')
    link = SessionLink(node, role)
    estop = node.create_client(SetBool, names.ESTOP) if role == 'ops' else None
    node.create_timer(0.25, link.heartbeat)
    worker = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    worker.start()
    previous = signal.signal(signal.SIGTERM, terminate)
    try:
        if role == 'gpu':
            _gpu(argv, directory, link, report, separate_vision=separate_vision)
        else:
            _ops(argv, root, directory, link, estop, report, separate_vision=separate_vision)
    except KeyboardInterrupt:
        report('Demo closed')
        return 130
    except (OSError, RuntimeError, sqlite3.Error, subprocess.SubprocessError) as exc:
        report(f'FAILED · {exc}')
        return 1
    finally:
        signal.signal(signal.SIGTERM, previous)
        rclpy.try_shutdown()
        worker.join()
        node.destroy_node()
