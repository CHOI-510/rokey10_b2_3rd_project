#!/usr/bin/env python3
"""Exercise staged A/B supply and paired CLEANUP in an isolated V2 Fake session."""

import time

import rclpy
from repair_common import names
from repair_control.cli import Cli
from repair_interfaces.msg import ItemRequest, TaskState
from repair_interfaces.srv import OpsCommand, WorkRequest

ITEMS = ('toolbox_A', 'toolbox_B')


def inventory(status):
    return {record.item: record.count for record in status.inventory if record.item in ITEMS}


def await_task(cli, task_id, timeout=65):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        cli.spin_for(0.25)
        task = next((entry for entry in cli.status.tasks if entry.task_id == task_id), None)
        if task is None:
            continue
        if task.step != last:
            print(task.task_id, task.step, flush=True)
            last = task.step
        if task.state == TaskState.SUCCESS:
            return
        if task.state in (TaskState.FAILED, TaskState.CANCELED):
            raise RuntimeError(f'{task_id}: {task.step}')
    raise RuntimeError(f'{task_id}: timeout')


def main():
    rclpy.init()
    cli = Cli()
    try:
        initial = inventory(cli.wait_status(25))
        nodes = set(cli.get_node_names_and_namespaces())
        required = {('fake_move_to_server', '/robot1'), ('fake_pick_place_server', '/robot1'),
                    ('fake_detect_server', '/')}
        forbidden = {'move_to_server', 'pick_place_server', 'detect_server'}
        if not required <= nodes or any(name in forbidden for name, _ in nodes):
            raise RuntimeError('This probe requires an isolated fully fake ROS graph')
        assert set(initial) == set(ITEMS) and min(initial.values()) > 0, initial
        for item in ITEMS:
            result = cli.call(WorkRequest, names.WORK_REQUEST, WorkRequest.Request(
                workplace='lift_1', robot_ids=['robot1'], items=[ItemRequest(item=item, count=1)]))
            assert result.accepted, result
            await_task(cli, result.task_id)
        before = inventory(cli.status)
        assert before == {item: initial[item] - 1 for item in ITEMS}, before
        result = cli.call(OpsCommand, names.OPS_COMMAND, OpsCommand.Request(
            command='CLEANUP', workplace='lift_1', robot_ids=['robot1']))
        assert result.accepted, result
        await_task(cli, result.task_id)
        assert inventory(cli.status) == initial, inventory(cli.status)
        print(f'PASS two supplies and CLEANUP; A/B inventory {initial} → {before} → {initial}', flush=True)
    finally:
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
