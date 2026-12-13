"""Production ControlNode and CLI with the repository's ROS Fake servers."""
import json
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter

from repair_common import names
from repair_control.cli import Cli, smoke
from repair_control.control_node import ControlNode
from repair_control.move_backend import ReservationBackend, RmfBackend
from repair_interfaces.msg import ItemRequest, TaskState
from repair_interfaces.srv import WorkRequest


def record(case, **observed):
    row = dict(case=case, **observed)
    print(json.dumps(row, ensure_ascii=False))
    with open('control_observations.jsonl', 'a') as output:
        output.write(json.dumps(row, ensure_ascii=False) + '\n')


def wait(cli, predicate, timeout=20):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        cli.spin_for(.10)
        if predicate():
            return
    raise AssertionError('observation timed out')


def api_publishers(cli):
    return sorted({p.node_name for p in cli.get_publishers_info_by_topic('/task_api_requests')})


def verify_fsm(node, cli):
    assert node.get_parameter('move_backend').value == 'fsm'
    assert isinstance(node.mover, ReservationBackend)
    wait(cli, lambda: all(robot.online() for robot in node.robots.values()) and 'd10_fake_control' in api_publishers(cli))
    assert smoke(cli, 35) == 0
    publishers = api_publishers(cli)
    assert 'control_node' not in publishers and 'd10_fake_control' in publishers
    assert node.db.tasks()[0]['state'] == 'SUCCESS'
    assert not node.db._all('SELECT * FROM equipment_log')
    record('default_fsm', backend=node.mover.name, rmf_publishers=publishers, task=node.db.tasks()[0]['state'])
    wait(cli, lambda: node.robots['robot1'].available())
    req = WorkRequest.Request(items=[ItemRequest(item=names.DRIVER, count=1)], robot_ids=['robot1'])
    reply = cli.call(WorkRequest, names.WORK_REQUEST, req)
    assert reply.accepted, reply.message
    wait(cli, lambda: node.tasks.get(reply.task_id).state == TaskState.ASSISTING)
    assert node.db.tasks()[0]['state'] == 'ASSISTING'
    record('before_restart', task_id=reply.task_id, state='ASSISTING',
           step_count=len(node.db._all('SELECT * FROM task_steps')))


def verify_restart(node):
    assert isinstance(node.mover, ReservationBackend)
    rows = node.db.tasks()
    assert len(rows) == 2 and rows[0]['state'] == 'CANCELED' and rows[1]['state'] == 'SUCCESS'
    assert not node.tasks.tasks
    with open('control_observations.jsonl') as original:
        before = next(row for row in map(json.loads, original) if row['case'] == 'before_restart')
    count = len(node.db._all('SELECT * FROM task_steps'))
    assert rows[0]['task_id'] == before['task_id'] and count == before['step_count']
    record('fsm_restart', observed='CANCELED', expected='no implicit cancellation',
           classification='documented_restart_policy', task_id=rows[0]['task_id'],
           note=rows[0]['note'], duplicate_steps=count - before['step_count'])


def verify_parameter(node, cli):
    assert isinstance(node.mover, RmfBackend) and node.mover.io is not None
    req = SetParameters.Request(parameters=[Parameter('move_backend', value='fsm').to_parameter_msg()])
    reply = cli.call(SetParameters, '/control_node/set_parameters', req)
    assert reply.results[0].successful
    assert node.get_parameter('move_backend').value == 'fsm'
    assert isinstance(node.mover, RmfBackend) and node.mover.name == 'rmf'
    record('live_switch', expected='FSM backend', observed=node.mover.name,
           declared=node.get_parameter('move_backend').value, classification='unimplemented_switch')


def main():
    mode = sys.argv[1]
    args = ['--ros-args', '-p', 'robots:=robot1,robot2', '-p', 'db_path:=fsm.db']
    if mode == 'parameter':
        args = ['--ros-args', '-p', 'robots:=robot1', '-p', 'db_path:=rmf_control.db',
                '-p', 'move_backend:=rmf']
    rclpy.init(args=args)
    node, cli = ControlNode(), Cli()
    spin = MultiThreadedExecutor(num_threads=6)
    spin.add_node(node)
    worker = threading.Thread(target=spin.spin)
    worker.start()
    try:
        if mode == 'fsm':
            verify_fsm(node, cli)
        elif mode == 'restart':
            verify_restart(node)
        elif mode == 'parameter':
            verify_parameter(node, cli)
        else:
            raise ValueError(mode)
    finally:
        spin.shutdown(timeout_sec=3)
        worker.join(timeout=3)
        if isinstance(node.mover, RmfBackend):
            node.mover.close()
        node.db.close()
        cli.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
