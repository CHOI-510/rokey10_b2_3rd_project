"""Own one isolated L1 launch, gate control startup and stop owned process groups."""

import argparse
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import time
from urllib.parse import urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from repair_common.rmf_graph import generate, load

from .l1_preflight import Preflight


def supervise(args):
    common = Path(get_package_share_directory('repair_common')) / 'config'
    nav = Path(get_package_share_directory('repair_navigation'))
    pin = Path(get_package_share_directory('repair_rmf')) / 'l1-adapter-revision'
    policy = load(common / 'rmf_policy.yaml')
    dependencies = load(common / 'rmf_dependencies.yaml')['deb_packages']
    rows = subprocess.check_output(
        ['dpkg-query', '-W', '-f=${Package}\t${Version}\n', *dependencies], text=True)
    if dict(line.split('\t') for line in rows.splitlines()) != dependencies:
        raise RuntimeError('Installed ROS/RMF dependencies differ from the Common L1 lock')
    expected = pin.read_text().splitlines()
    adapter = Path(importlib.util.find_spec('repair_rmf.adapter').origin)
    if expected != [policy['adapter']['revision'], hashlib.sha256(adapter.read_bytes()).hexdigest()]:
        raise RuntimeError('Installed RMF adapter differs from pinned L1 build')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = policy['dds_discovery']
    os.environ['RMW_IMPLEMENTATION'] = policy['rmw']
    if not 1 <= args.domain <= 232:
        raise ValueError('Use a dedicated DDS domain in 1..232')
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_LOG_DIR'] = str(args.run / 'ros')
    owner_lock = Path(f'/tmp/repair-l1-{os.getuid()}-{args.domain}.lock')
    with owner_lock.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError(f'L1 domain already owned: {args.domain}') from error
        launch(args, common, nav, policy)


def launch(args, common, nav, policy):
    args.run.mkdir()
    snapshot = args.run / 'common'
    shutil.copytree(common, snapshot)
    os.environ['REPAIR_CONFIG_DIR'] = str(snapshot)
    graph = args.run / 'graph'
    report = generate(snapshot, nav / 'maps/shop.yaml', nav / 'params/nav2_params.yaml', graph)
    allowed = report['public_destinations'] if args.profile == 'fake' else report['live_allowlist']
    log = args.run / 'infrastructure.log'
    groups = []
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    identity = Path('/proc/self/stat').read_text().rsplit(')', 1)[1].split()[19]
    (args.run / 'owner.json').write_text(json.dumps({'pid': os.getpid(), 'start_ticks': identity}))

    def alive():
        if stop:
            raise InterruptedError()
        if any(proc.poll() is not None for proc in groups):
            raise RuntimeError('Owned L1 launch exited early')

    def start(path, launch_file, **params):
        with path.open('w') as stream:
            groups.append(subprocess.Popen(
                ['ros2', 'launch', 'repair_bringup', launch_file, *
                 (f'{key}:={value}' for key, value in params.items())],
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True, cwd=args.run))

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node('l1_supervisor')
    checks = None
    try:
        checks = Preflight(node, policy['robot_id'], args.profile == 'live', policy)
        until = time.monotonic() + 2
        while time.monotonic() < until:
            alive()
            rclpy.spin_once(node, timeout_sec=0.1)
            counts = checks.counts()
            existing = counts.copy()
            if args.external_nav and existing['move_to'] == 1:
                existing['move_to'] = 0
            if any(existing.values()) or checks.summon.service_is_ready():
                raise RuntimeError(f'DDS domain already has an L1 participant: {counts}')
        uri = urlparse(policy['server_uri'])
        if uri.hostname != '127.0.0.1' or uri.port is None:
            raise RuntimeError('L1 relay must use a dedicated loopback URL')
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind((uri.hostname, uri.port))
        start(log, 'l1_rmf.launch.py', common=snapshot, graph_dir=graph, profile=args.profile,
              external_nav=str(args.external_nav).lower())
        checks.wait(False, log, alive)
        start(args.run / 'control.log', 'pc_b.launch.py', robots=policy['robot_id'], move_backend='rmf',
              rmf_pose_source='amcl' if args.profile == 'fake' else 'tf',
              rmf_allowed_waypoints=','.join(allowed), db_path=args.db,
              gui=str(args.gui).lower(), web=str(args.web).lower())
        checks.wait(True, log, alive)
        print('L1_READY', checks.counts(), flush=True)
        (args.run / 'ready').write_text('PASS\n')
        while not stop:
            alive()
            rclpy.spin_once(node, timeout_sec=0.2)
            if max(checks.counts().values()) > 1:
                raise RuntimeError('Duplicate L1 participant appeared during execution')
    except InterruptedError:
        pass
    finally:
        if checks is not None and len(groups) == 2:
            try:
                stopped = checks.request_stop()
            except Exception as error:
                print(f'L1 shutdown E-stop error: {error}', flush=True)
                stopped = False
            print(f'L1 shutdown stop_observed={stopped}', flush=True)
        for proc in groups:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in groups:
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=10)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=lambda p: Path(p).resolve(), required=True)
    parser.add_argument('--db', type=lambda p: Path(p).resolve(), required=True)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--profile', choices=['fake', 'live'], default='fake')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--web', action='store_true')
    parser.add_argument('--external-nav', action='store_true', help='Reuse the live Nav2 and MoveTo servers')
    args = parser.parse_args()
    if args.external_nav and args.profile != 'live':
        parser.error('--external-nav requires --profile live')
    supervise(args)


if __name__ == '__main__':
    main()
