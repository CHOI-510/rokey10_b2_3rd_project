"""Observe sensor loss and final velocity while an independent test injects the fault."""

import argparse
import json
import math
import os
from pathlib import Path
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot', choices=[f'robot{i}' for i in range(1, 5)])
    parser.add_argument('input', choices=('imu', 'wheel_states'))
    parser.add_argument('--freshness', required=True, type=float, help='Configured wall freshness in s')
    parser.add_argument('--observe', type=float, default=2.0, help='Post-deadline wall observation in s')
    parser.add_argument('--timeout', type=float, default=45.0)
    args = parser.parse_args()
    if min(args.freshness, args.observe, args.timeout) <= 0:
        parser.error('durations must be positive')

    node = None
    rclpy.init(args=[])
    start = time.monotonic()
    prefix = f'/{args.robot}'
    readings = {'sensor': [], 'upstream': [], 'final': []}
    final_topic = f'{prefix}/cmd_vel'
    deadline_at = None

    def elapsed():
        return time.monotonic() - start

    def saw_input(_):
        readings['sensor'].append(elapsed())

    def command(stage, msg):
        vector = [msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z]
        motion = any(not math.isfinite(x) or abs(x) > 1e-6 for x in vector)
        readings[stage].append((elapsed(), motion))

    try:
        node = rclpy.create_node('drive_cutoff_probe')
        node.create_subscription(Imu if args.input == 'imu' else JointState,
                                 f'{prefix}/{args.input}', saw_input, qos_profile_sensor_data)
        for stage, topic in [('upstream', f'{prefix}/cmd_vel_monitored'), ('final', final_topic)]:
            node.create_subscription(Twist, topic, lambda msg, s=stage: command(s, msg),
                                     qos_profile_sensor_data)
        armed = False
        publishers = set()
        while elapsed() < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.02)
            publishers.add(node.count_publishers(final_topic))
            sensor = readings['sensor']
            if not armed and sensor and any(m for _, m in readings['final']):
                armed = True
                print('Armed after actual nonzero final command. Apply the controlled input cut.', flush=True)
            if armed and elapsed() - sensor[-1] >= args.freshness:
                deadline_at = sensor[-1] + args.freshness
                if elapsed() - deadline_at >= args.observe:
                    break
            else:
                deadline_at = None
        post_final = [(t, m) for t, m in readings['final'] if deadline_at is not None and t >= deadline_at]
        post_up = [(t, m) for t, m in readings['upstream'] if deadline_at is not None and t >= deadline_at]
        # Require repeat observations spanning the window, and continued upstream actuation attempts.
        sustained = len(post_final) >= 3 and post_final[-1][0] - post_final[0][0] >= args.observe * 0.8
        if any(m for _, m in post_final) or any(count > 1 for count in publishers):
            result = 'FAIL'
        elif sustained and sum(m for _, m in post_up) >= 3 and 1 in publishers:
            result = 'PASS'
        else:
            result = 'INCONCLUSIVE'
        output = Path(os.environ['EXPERIMENT_RUN_DIR'], 'drive_cutoff.json')
        output.write_text(json.dumps({'result': result, 'timebase': 'wall_monotonic_s',
                                      'cutoff_deadline_s': deadline_at,
                                      'publisher_counts': sorted(publishers), **readings}, indent=2) + '\n')
        print(result, flush=True)
        return int(result != 'PASS')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
