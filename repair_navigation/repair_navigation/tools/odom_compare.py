#!/usr/bin/env python3
"""Record and compare GT, wheel, EKF and AMCL odometry for one robot.

The common time axis uses GT timestamps inside the overlap of all four sources.
Other streams are linearly interpolated (shortest-angle interpolation for yaw),
never extrapolated, then rigidly aligned to GT at the first common sample.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time


SERIES = ('ground_truth', 'wheel_odom', 'filtered', 'amcl_pose')
FIELDS = ('stamp_s', 'series', 'x_m', 'y_m', 'yaw_rad', 'position_error_m',
          'yaw_error_rad', 'cumulative_path_drift_m', 'cumulative_yaw_drift_rad')


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_samples(samples):
    """Sort samples, reject invalid rows, and keep the last duplicate timestamp."""
    result = {}
    for row in sorted(samples, key=lambda r: float(r[0])):
        stamp, x, y, yaw = map(float, row)
        if not all(map(math.isfinite, (stamp, x, y, yaw))):
            continue
        result[stamp] = (stamp, x, y, wrap_angle(yaw))
    return list(result.values())


def interpolate_pose(samples, stamp):
    """Interpolate x/y and the shortest yaw arc. Return None out of range."""
    if not samples or stamp < samples[0][0] or stamp > samples[-1][0]:
        return None
    lo, hi = 0, len(samples) - 1
    while lo <= hi:
        mid = (lo + hi) // 2
        if samples[mid][0] < stamp:
            lo = mid + 1
        elif samples[mid][0] > stamp:
            hi = mid - 1
        else:
            return samples[mid][1:]
    before, after = samples[hi], samples[lo]
    ratio = (stamp - before[0]) / (after[0] - before[0])
    return (before[1] + ratio * (after[1] - before[1]),
            before[2] + ratio * (after[2] - before[2]),
            wrap_angle(before[3] + ratio * wrap_angle(after[3] - before[3])))


def align_pose(pose, source_origin, target_origin):
    """Apply a planar rigid transform mapping source_origin onto target_origin."""
    sx, sy, syaw = source_origin
    tx, ty, tyaw = target_origin
    rotation = wrap_angle(tyaw - syaw)
    c, s = math.cos(rotation), math.sin(rotation)
    dx, dy = pose[0] - sx, pose[1] - sy
    return (tx + c * dx - s * dy, ty + s * dx + c * dy,
            wrap_angle(pose[2] + rotation))


def compare_series(raw_series):
    """Return long-form rows and summary for the common GT time base."""
    series = {name: normalize_samples(raw_series.get(name, [])) for name in SERIES}
    missing = [name for name, data in series.items() if not data]
    if missing:
        raise ValueError(f'missing odometry series: {missing}')
    start = max(data[0][0] for data in series.values())
    end = min(data[-1][0] for data in series.values())
    if start > end:
        raise ValueError('the four odometry streams have no common time interval')
    timeline = [row[0] for row in series['ground_truth'] if start <= row[0] <= end]
    if not timeline:
        timeline = [start]
    reference_at_start = interpolate_pose(series['ground_truth'], start)
    origins = {'ground_truth': reference_at_start}
    for name in SERIES[1:]:
        origins[name] = interpolate_pose(series[name], start)

    previous = {}
    cumulative_distance = {name: 0.0 for name in SERIES}
    cumulative_yaw = {name: 0.0 for name in SERIES}
    output = []
    max_position = {name: 0.0 for name in SERIES}
    max_yaw = {name: 0.0 for name in SERIES}
    squared_position = dict.fromkeys(SERIES, 0.0)
    squared_yaw = dict.fromkeys(SERIES, 0.0)
    for stamp in timeline:
        reference = interpolate_pose(series['ground_truth'], stamp)
        poses = {'ground_truth': reference}
        for name in SERIES[1:]:
            source = interpolate_pose(series[name], stamp)
            poses[name] = align_pose(source, origins[name], origins['ground_truth'])
        for name, pose in poses.items():
            pos_error = math.hypot(pose[0] - reference[0], pose[1] - reference[1])
            yaw_error = wrap_angle(pose[2] - reference[2])
            if name != 'ground_truth' and name in previous:
                old_pose, old_reference = previous[name]
                source_step = math.hypot(pose[0] - old_pose[0], pose[1] - old_pose[1])
                reference_step = math.hypot(reference[0] - old_reference[0],
                                            reference[1] - old_reference[1])
                cumulative_distance[name] += abs(source_step - reference_step)
                source_turn = wrap_angle(pose[2] - old_pose[2])
                reference_turn = wrap_angle(reference[2] - old_reference[2])
                cumulative_yaw[name] += abs(wrap_angle(source_turn - reference_turn))
            previous[name] = (pose, reference)
            squared_position[name] += pos_error ** 2
            squared_yaw[name] += yaw_error ** 2
            max_position[name] = max(max_position[name], pos_error)
            max_yaw[name] = max(max_yaw[name], abs(yaw_error))
            output.append({
                'stamp_s': stamp, 'series': name, 'x_m': pose[0], 'y_m': pose[1],
                'yaw_rad': pose[2], 'position_error_m': pos_error, 'yaw_error_rad': yaw_error,
                'cumulative_path_drift_m': cumulative_distance[name],
                'cumulative_yaw_drift_rad': cumulative_yaw[name],
            })
    summary = {
        'timebase': 'header timestamp seconds; GT sample timestamps in shared overlap',
        'interpolation': 'linear x/y; shortest-arc yaw; no extrapolation',
        'alignment': 'rigid x/y/yaw transform at first common timestamp',
        'samples': len(timeline), 'start_s': start, 'end_s': end,
        'position_rmse_m': {name: math.sqrt(value / len(timeline))
                            for name, value in squared_position.items()},
        'yaw_rmse_rad': {name: math.sqrt(value / len(timeline))
                         for name, value in squared_yaw.items()},
        'source_timing': {name: timing_stats(raw_series.get(name, []), data)
                          for name, data in series.items()},
        'max_position_error_m': max_position, 'max_abs_yaw_error_rad': max_yaw,
        'final_cumulative_path_drift_m': cumulative_distance,
        'final_cumulative_yaw_drift_rad': cumulative_yaw,
    }
    return output, summary


def timing_stats(raw, samples):
    from statistics import median

    intervals = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    return {
        'received': len(raw),
        'unique_valid': len(samples),
        'duplicate_or_invalid': len(raw) - len(samples),
        'median_period_s': median(intervals) if intervals else None,
        'max_gap_s': max(intervals, default=None),
    }


def read_csv(path):
    series = {name: [] for name in SERIES}
    with Path(path).open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        required = {'series', 'stamp_s', 'x_m', 'y_m', 'yaw_rad'}
        if not reader.fieldnames or not required <= set(reader.fieldnames):
            raise ValueError(f'input CSV requires columns: {sorted(required)}')
        for row in reader:
            name = row['series']
            if name not in series:
                continue
            series[name].append(tuple(float(row[key]) for key in ('stamp_s', 'x_m', 'y_m', 'yaw_rad')))
    return series


def write_outputs(rows, summary, output_csv, plot_path=None):
    output_csv = Path(output_csv)
    output_csv.parent.mkdir(parents=True, exist_ok=True)
    with output_csv.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    output_csv.with_suffix('.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    if plot_path:
        plot_comparison(rows, Path(plot_path))


def plot_comparison(rows, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    path.parent.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for name in SERIES:
        points = [row for row in rows if row['series'] == name]
        if not points:
            continue
        t = [row['stamp_s'] for row in points]
        label = f'{name} (n={len(points)})'
        axes[0].plot(t, [row['position_error_m'] for row in points], label=label)
        axes[1].plot(t, [math.degrees(row['yaw_error_rad']) for row in points], label=label)
        axes[2].plot(t, [row['cumulative_path_drift_m'] for row in points], label=label)
    axes[0].set_ylabel('position error (m)')
    axes[1].set_ylabel('yaw error (deg)')
    axes[2].set_ylabel('cumulative path drift (m)')
    axes[2].set_xlabel('header time (s)')
    for axis in axes:
        axis.grid(alpha=0.25)
        axis.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def collect_ros(namespace, duration, output, plot, ground_truth_topic="odom"):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    class Collector(Node):
        def __init__(self):
            super().__init__('odom_compare', parameter_overrides=[
                Parameter('use_sim_time', value=True)])
            self.frames = {name: set() for name in SERIES}
            self.age = {name: [] for name in SERIES}
            self.clock_rewound = False
            from rclpy.clock import JumpThreshold
            from rclpy.duration import Duration
            self.jump = self.get_clock().create_jump_callback(
                JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=False),
                post_callback=self.on_rewind)

            self.data = {name: [] for name in SERIES}
            prefix = '/' + namespace.strip('/') + '/'
            for name, topic in (('ground_truth', ground_truth_topic), ('wheel_odom', 'wheel/odom'),
                                ('filtered', 'odometry/filtered')):
                self.create_subscription(Odometry, topic if topic.startswith("/") else prefix + topic,
                                         lambda msg, key=name: self.add_odom(key, msg), 50)
            self.create_subscription(PoseWithCovarianceStamped, prefix + 'amcl_pose',
                                     lambda msg: self.add_pose('amcl_pose', msg), 50)
            self.started = time.monotonic()
            self.timer = self.create_timer(0.1, self.check_done,
                                          clock=Clock(clock_type=ClockType.STEADY_TIME))

        @staticmethod
        def stamp(msg):
            return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        def on_rewind(self, _jump):
            self.clock_rewound = True

        def add_odom(self, name, msg):
            self.add_pose(name, msg)

        def add_pose(self, name, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            stamp = self.stamp(msg)
            now = self.get_clock().now().nanoseconds * 1e-9
            if stamp <= 0:
                return
            if now > 0:
                self.age[name].append(now - stamp)
            self.frames[name].add(msg.header.frame_id)
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            self.data[name].append((stamp, p.x, p.y, yaw))

        def check_done(self):
            if time.monotonic() - self.started < duration:
                return
            try:
                if self.clock_rewound:
                    raise ValueError('simulation clock rewound; collect one epoch per run')
                if any(len(frames) > 1 or '' in frames for frames in self.frames.values()):
                    raise ValueError('an input changed frames or omitted its frame_id')
                rows, summary = compare_series(self.data)
                summary['source_frames'] = {name: sorted(frames)
                                            for name, frames in self.frames.items()}
                summary['receipt_age_sim_s'] = {
                    name: {'samples': len(ages), 'min': min(ages, default=None),
                           'max': max(ages, default=None)}
                    for name, ages in self.age.items()
                }
                write_outputs(rows, summary, output, plot)
                self.get_logger().info(f'Wrote {len(rows)} comparison rows to {output}')
            except ValueError as exc:
                self.get_logger().error(str(exc))
                self.exit_code = 2
            rclpy.shutdown()

    rclpy.init()
    collector = Collector()
    collector.exit_code = 0
    try:
        rclpy.spin(collector)
    finally:
        code = collector.exit_code
        collector.destroy_node()
        rclpy.try_shutdown()
    return code


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='robot1')
    parser.add_argument('--ground-truth-topic', default='odom', help='relative to namespace or absolute')
    parser.add_argument('--duration', type=float, default=60.0, help='wall-time collection duration, seconds')
    parser.add_argument('--output', default='odom_compare.csv')
    parser.add_argument('--plot', default='odom_compare.png')
    parser.add_argument('--input-csv', help='offline input with series,stamp_s,x_m,y_m,yaw_rad columns')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('--duration must be finite and positive')
    if args.input_csv:
        rows, summary = compare_series(read_csv(args.input_csv))
        write_outputs(rows, summary, args.output, args.plot)
        return 0
    return collect_ros(args.namespace, args.duration, args.output, args.plot, args.ground_truth_topic)


if __name__ == '__main__':
    raise SystemExit(main())
