#!/usr/bin/env python3
"""Monitor two robot ROS topics and lift commands during an Isaac run."""
import argparse
import csv
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Monitor(Node):
    def __init__(self, duration, output):
        super().__init__('isaac_two_robot_validation')
        self.duration = duration
        self.started = None
        self.start_deadline = time.monotonic() + 180.0
        self.counts = {robot: {'scan': 0, 'odom': 0, 'drive_mode': 0,
                               'last_scan': 0.0, 'pose_first': None, 'pose_last': None}
                       for robot in ('robot1', 'robot2')}
        self.vel_pubs = {}
        self.result_subs = []
        self.equip_pubs = {}
        self.results = {}
        self.operations = [('lift_1', 'raise'), ('lift_1', 'lower'),
                           ('lift_2', 'raise'), ('lift_2', 'lower')]
        self.op_index = 0
        self.active_op = None
        self.op_deadline = None
        self.op_sent_at = None
        self.last_zero = 0.0
        self.last_row = 0.0
        self.last_scan_counts = {robot: 0 for robot in self.counts}
        self.scan_stalls = {robot: None for robot in self.counts}
        self.output = output
        self.csv_file = open(os.path.join(output, 'measurements.csv'), 'w', newline='', encoding='utf-8')
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=[
            'wall_s', 'robot', 'scan_count', 'valid_beams_last_scan', 'odom_count',
            'odom_x_m', 'odom_y_m', 'drive_mode_count', 'cmd_vel_subscribers',
        ])
        self.csv_writer.writeheader()
        self.scan_subs = []
        self.odom_subs = []
        self.mode_subs = []
        for robot in self.counts:
            self.vel_pubs[robot] = self.create_publisher(Twist, f'/{robot}/cmd_vel', 10)
            self.create_subscription(LaserScan, f'/{robot}/scan',
                                     lambda msg, r=robot: self.on_scan(r, msg),
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, f'/{robot}/odom',
                                     lambda msg, r=robot: self.on_odom(r, msg), 10)
            self.create_subscription(String, f'/{robot}/drive_mode',
                                     lambda _msg, r=robot: self.on_mode(r), 10)
        for lift in ('lift_1', 'lift_2'):
            self.equip_pubs[lift] = self.create_publisher(String, f'/{lift}/equip_cmd', 10)
            self.result_subs.append(self.create_subscription(
                String, f'/{lift}/equip_result', lambda msg, e=lift: self.on_result(e, msg), 10))
        self.timer = self.create_timer(0.1, self.tick)

    def on_scan(self, robot, msg):
        state = self.counts[robot]
        state['scan'] += 1
        state['last_scan'] = time.monotonic()
        state['valid_beams_last_scan'] = sum(1 for value in msg.ranges if math.isfinite(value))

    def on_odom(self, robot, msg):
        state = self.counts[robot]
        pose = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        state['odom'] += 1
        if state['pose_first'] is None:
            state['pose_first'] = pose
        state['pose_last'] = pose

    def on_mode(self, robot):
        self.counts[robot]['drive_mode'] += 1

    def on_result(self, lift, msg):
        parts = msg.data.split()
        if len(parts) >= 2 and parts[1] != 'phase':
            self.results[parts[0]] = {'lift': lift, 'response': ' '.join(parts[1:]),
                                      'wall_s': time.monotonic() - self.started if self.started else None}
            if self.active_op and parts[0] == self.active_op[0]:
                self.active_op = None
                self.op_index += 1

    def start_validation(self, now):
        self.started = now
        self.start_deadline = None
        self.get_logger().info('both scan streams detected; timed validation started')

    def write_measurements(self, now):
        elapsed = now - self.started
        for robot, state in self.counts.items():
            pose = state['pose_last'] or ['', '']
            self.csv_writer.writerow({
                'wall_s': f'{elapsed:.3f}', 'robot': robot,
                'scan_count': state['scan'],
                'valid_beams_last_scan': state.get('valid_beams_last_scan', 0),
                'odom_count': state['odom'], 'odom_x_m': pose[0], 'odom_y_m': pose[1],
                'drive_mode_count': state['drive_mode'],
                'cmd_vel_subscribers': self.vel_pubs[robot].get_subscription_count(),
            })
        self.csv_file.flush()

    def send_next_operation(self, now):
        if self.active_op or self.op_index >= len(self.operations):
            return
        lift, operation = self.operations[self.op_index]
        publisher = self.equip_pubs[lift]
        if publisher.get_subscription_count() < 1:
            return
        cid = f'robot2qa-{self.op_index + 1}'
        publisher.publish(String(data=f'{cid} {operation}'))
        self.active_op = (cid, lift, operation)
        self.op_sent_at = now
        self.op_deadline = now + 35.0
        self.get_logger().info(f'sent {lift} {operation} ({cid})')

    def tick(self):
        now = time.monotonic()
        if self.started is None:
            if all(self.counts[r]['scan'] > 0 for r in self.counts):
                self.start_validation(now)
            elif self.start_deadline and now >= self.start_deadline:
                self.fail('did not receive scans from both robots within 180 s')
            return

        for robot, state in self.counts.items():
            if state['scan'] != self.last_scan_counts[robot]:
                self.last_scan_counts[robot] = state['scan']
                self.scan_stalls[robot] = None
            elif self.scan_stalls[robot] is None:
                self.scan_stalls[robot] = now
            elif now - self.scan_stalls[robot] > 30.0:
                self.fail(f'{robot} scan stalled for over 30 s')
                return

        if now - self.last_zero >= 0.5:
            zero = Twist()
            for publisher in self.vel_pubs.values():
                if publisher.get_subscription_count() < 1:
                    self.fail('robot cmd_vel subscriber missing')
                    return
                publisher.publish(zero)
            self.last_zero = now

        if self.active_op and now >= self.op_deadline:
            self.fail(f'lift command timeout: {self.active_op}')
            return
        self.send_next_operation(now)

        if now - self.last_row >= 1.0:
            self.last_row = now
            self.write_measurements(now)
        if now - self.started >= self.duration:
            self.finish()

    def fail(self, reason):
        self.get_logger().error(reason)
        self.write_summary('FAIL', reason)
        rclpy.shutdown()

    def finish(self):
        failed = [cid for cid, value in self.results.items() if value['response'] != 'ok']
        pending = [f'{lift}:{op}' for lift, op in self.operations[self.op_index:]]
        if failed or pending:
            self.fail(f'lift_results_failed={failed}; pending_operations={pending}')
            return
        self.write_summary('PASS', 'both scans remained active; cmd_vel subscribers received zeros; all lift cycles ok')
        rclpy.shutdown()

    def write_summary(self, status, outcome):
        elapsed = time.monotonic() - self.started if self.started else 0.0
        with open(os.path.join(self.output, 'topic_summary.json'), 'w', encoding='utf-8') as stream:
            json.dump({'status': status, 'outcome': outcome, 'wall_s': elapsed,
                       'robots': self.counts, 'lift_results': self.results},
                      stream, indent=2, ensure_ascii=False)
        self.csv_file.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=300.0)
    parser.add_argument('--output', default=os.environ.get('EXPERIMENT_RUN_DIR', '/tmp'))
    args = parser.parse_args()
    rclpy.init()
    node = Monitor(args.duration, args.output)
    try:
        rclpy.spin(node)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
