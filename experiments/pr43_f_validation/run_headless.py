"""Run an isolated Isaac wrist publisher and verify packets with a ROS client."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import mkdtemp


ROOT = Path(__file__).resolve().parents[2]


def stop_session(isaac):
    try:
        os.killpg(isaac.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        isaac.wait(timeout=18)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(isaac.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        isaac.wait()
        raise RuntimeError('owned Isaac session required forced cleanup')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--isaac-dir', required=True, type=Path)
    parser.add_argument('--scene', required=True, type=Path)
    parser.add_argument('--domain', required=True, type=int, choices=range(0, 233), metavar='ISOLATED_DDS_DOMAIN')
    parser.add_argument('--robots', default='robot1')
    parser.add_argument('--timeout', default=75, type=float)
    args = parser.parse_args()
    if not args.scene.is_file() or not (args.isaac_dir / 'python.sh').is_file():
        parser.error('existing prepared scene USD and Isaac installation required')
    robots = args.robots.split(',')
    if not robots or len(set(robots)) != len(robots) or not set(robots) <= {
        'robot1', 'robot2', 'robot3', 'robot4',
    }:
        parser.error('provide unique configured robot IDs')
    if not args.timeout > 0:
        parser.error('timeout must be positive')
    run_dir = Path(os.environ.get('EXPERIMENT_RUN_DIR') or mkdtemp(prefix='pr43-headless-')).resolve()
    ros_home = run_dir / 'ros'
    ros_home.mkdir()
    log = run_dir / 'isaac.log'
    env = dict(os.environ, ROS_HOME=str(ros_home), ROS_DOMAIN_ID=str(args.domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOCALHOST_ONLY='1',
               ISAAC_DIR=str(args.isaac_dir.resolve()), ISAAC_LOG_PATH=str(log),
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'fastdds_whitelist.xml'))
    print(f'Isaac log: {log}', flush=True)
    launcher = ROOT / 'isaacpjt/repair_shop/run_isaac.sh'
    probe = Path(__file__).with_name('probe_wrist.py')
    with (run_dir / 'isaac-launcher.log').open('w') as stream:
        isaac = subprocess.Popen([
            str(launcher), '--headless', '--robots', args.robots, '--physics-lidar',
            '--play-on-start', '--environment', 'unified', '--wrist-camera',
            '--scene-usd', str(args.scene.resolve()),
        ], cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            probe_args = [part for robot in robots for part in ('--robot', robot)]
            subprocess.run(
                [sys.executable, str(probe), *probe_args, '--timeout', str(args.timeout)],
                env=env, timeout=args.timeout + 10, check=True,
            )
            if isaac.poll() is not None:
                raise RuntimeError(f'Isaac exited before the probe completed ({isaac.returncode})')
        finally:
            stop_session(isaac)


if __name__ == '__main__':
    main()
