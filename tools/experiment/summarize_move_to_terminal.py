"""Extract terminal-alignment evidence from a single robot's MoveTo log."""

import argparse
import json
import math
from pathlib import Path
import re

from repair_navigation.terminal_alignment import (
    HEADING_TOLERANCE_RAD, POSITION_TOLERANCE_M, STOP_SPEED_LIMIT_MPS,
    STOP_TURN_LIMIT_RADPS,
)

SAMPLE = re.compile(
    r'position error=([-\d.]+) m, yaw error=([-\d.]+) rad, '
    r'speed=([-\d.]+) m/s, yaw speed=([-\d.]+) rad/s')
APPROACH = re.compile(r'Nav2 approach ended with status (\d+)')


def summarize(log):
    evidence = {'findings': [], 'last_terminal_sample': None, 'nav2_status': None,
                'logged_hold_minimum_sim_s': None}
    # ROS terminal metric logs are rounded to three digits. Near-boundary values are ambiguous.
    for line in log.splitlines():
        if result := APPROACH.search(line):
            evidence['nav2_status'] = int(result[1])
            evidence['findings'].append('nav2_approach_unsuccessful')
        if any(text in line for text in ('Terminal pose unavailable', 'TF is stale',
                                         'Filtered odometry stamp is stale',
                                         'lost the clock or filtered odometry', 'clock reset')):
            evidence['findings'].append('localization_or_time_unavailable')
        if 'Pose is outside the terminal correction envelope' in line:
            evidence['findings'].append('outside_correction_envelope_axis_unknown')
        timed_out = 'Terminal pose timed out' in line
        if timed_out or 'simulation timeout' in line:
            evidence['findings'].append('terminal_timeout')
        if 'Terminal pose held for at least 1.0 s' in line:
            evidence['logged_hold_minimum_sim_s'] = 1.0
        if sample := SAMPLE.search(line):
            names = ('position_m', 'yaw_rad', 'linear_mps', 'angular_radps')
            values = [float(value) for value in sample.groups()]
            evidence['last_terminal_sample'] = dict(zip(names, values))
            if timed_out and all(map(math.isfinite, values)):
                limits = (POSITION_TOLERANCE_M, HEADING_TOLERANCE_RAD,
                          STOP_SPEED_LIMIT_MPS, STOP_TURN_LIMIT_RADPS)
                definite = [key for key, value, limit in zip(names, values, limits)
                            if abs(value) - 0.0005 > limit]
                evidence['findings'].extend(f'limit_exceeded:{key}' for key in definite)
                if all(abs(value) + 0.0005 <= limit for value, limit in zip(values, limits)):
                    evidence['findings'].append('hold_not_confirmed_despite_final_sample_within_limits')
    evidence['findings'] = list(dict.fromkeys(evidence['findings']))
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.log.read_text(encoding='utf-8', errors='replace')), indent=2))


if __name__ == '__main__':
    main()
