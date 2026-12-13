"""Send configured MoveTo goals and record client-side action evidence."""

import argparse
import json
import math
import os
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from repair_common.config_loader import load_locations, location_xyyaw
from repair_interfaces.action import MoveTo
import rclpy
from rclpy.action import ActionClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('targets', nargs='+', metavar='ROBOT=LOCATION')
    args = parser.parse_args()
    output = Path(os.environ['EXPERIMENT_RUN_DIR'], 'move_to_results.json')
    config = load_locations()
    goals = {}
    for target in args.targets:
        robot, sep, location = target.partition('=')
        if not sep or robot not in {f'robot{i}' for i in range(1, 5)} or robot in goals:
            parser.error(f'invalid or repeated target: {target}')
        if location not in config['locations']:
            parser.error(f'unknown location: {location}')
        goals[robot] = (location, location_xyyaw(config, location))

    rclpy.init(args=[])
    node = rclpy.create_node('gpu_move_to_probe')
    monotonic_start = time.monotonic()
    wall_elapsed = lambda: round(time.monotonic() - monotonic_start, 6)
    rows = {}
    handles = {}
    submissions = {}
    results = {}
    try:
        clients = {robot: ActionClient(node, MoveTo, f'/{robot}/move_to') for robot in goals}
        for robot, client in clients.items():
            if not client.wait_for_server(timeout_sec=5.0):
                raise RuntimeError(f'{robot}: MoveTo action server unavailable')
        for robot, (location, (x, y, yaw)) in goals.items():
            if not all(map(math.isfinite, (x, y, yaw))):
                raise ValueError(f'{robot}: invalid configured coordinates')
            rows[robot] = {'location': location, 'x_m': x, 'y_m': y, 'yaw_rad': yaw,
                           'sent_wall_s': wall_elapsed(), 'status': None, 'success': None}
            submissions[robot] = clients[robot].send_goal_async(MoveTo.Goal(x=x, y=y, yaw=yaw))
        deadline = time.monotonic() + 310
        while time.monotonic() < deadline and any(row['status'] is None for row in rows.values()):
            rclpy.spin_once(node, timeout_sec=0.2)
            for robot, future in submissions.items():
                if robot in handles or not future.done():
                    continue
                handle = handles[robot] = future.result()
                if handle.accepted:
                    row = rows[robot]
                    row['uuid_hex'] = bytes(handle.goal_id.uuid).hex()
                    row['accepted_wall_s'] = wall_elapsed()
                    results[robot] = handle.get_result_async()
                else:
                    rows[robot]['status'] = 'REJECTED'
            for robot, future in results.items():
                row = rows[robot]
                if row['status'] is None and future.done():
                    result = future.result()
                    row.update(status=result.status, success=result.result.success,
                               result_wall_s=wall_elapsed())
        return int(not all(row['status'] == GoalStatus.STATUS_SUCCEEDED and row['success']
                           for row in rows.values()))
    finally:
        cancellations = []
        for robot, row in rows.items():
            if row['status'] is None:
                future = submissions[robot]
                if robot not in handles and future.done():
                    handles[robot] = future.result()
                handle = handles.get(robot)
                if handle is not None and handle.accepted:
                    cancellations.append((row, handle.cancel_goal_async()))
        deadline = time.monotonic() + 5
        while any(not future.done() for _, future in cancellations) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        for row, future in cancellations:
            row['cancel_acknowledged'] = bool(future.done() and future.result().goals_canceling)
        output.write_text(json.dumps(rows, indent=2) + '\n', encoding='utf-8')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
