"""Read the live control node's per-robot readiness. Never starts motion."""

import argparse
import json
import time

import rclpy
from std_msgs.msg import String

from repair_common.config_loader import load_robots


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robots', help='Comma-separated IDs; defaults to Common active list')
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument('--wait-ready', action='store_true',
                        help='Wait for all requested robots to become READY within the timeout')
    parser.add_argument('--diagnostics', action='store_true', help='Show source stamps and wall ages')
    args = parser.parse_args()
    config = load_robots()
    ids = args.robots.split(',') if args.robots else config['active']
    if not ids or set(ids) - config['robots'].keys() or args.timeout <= 0:
        parser.error('invalid robot IDs or timeout')
    rclpy.init()
    node = rclpy.create_node('runtime_preflight_cli')
    states = {}
    try:
        for robot in ids:
            node.create_subscription(String, f'/{robot}/runtime_preflight',
                                     lambda msg, rid=robot: states.update({rid: json.loads(msg.data)}), 10)
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            if all(rid in states and (not args.wait_ready or states[rid]['state'] == 'READY') for rid in ids):
                break
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
        rows = [states.get(robot, {'robot': robot, 'state': 'UNKNOWN', 'reasons': ['no live diagnostics']})
                for robot in ids]
        for result in rows:
            print(result['robot'], result['state'], ', '.join(result['reasons']))
            if args.diagnostics:
                print(json.dumps({'samples': result.get('samples', {}),
                                  'drive_reason': result.get('drive_reason')}, sort_keys=True))
        return 0 if all(result['state'] == 'READY' for result in rows) else 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
