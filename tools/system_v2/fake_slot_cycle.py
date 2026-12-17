"""Exercise the running isolated fake_slots launch through ROS services."""
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from repair_common import names
from repair_control.cli import Cli
from repair_interfaces.msg import ItemRequest, TaskState
from repair_interfaces.srv import OpsCommand, WorkRequest


def completed(cli, tid):
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        cli.spin_for(0.2)
        for task in cli.status.tasks:
            if task.task_id != tid:
                continue
            if task.state in (TaskState.FAILED, TaskState.CANCELED):
                raise RuntimeError(f'{tid}: {task.step}')
            if task.state == TaskState.SUCCESS:
                print(tid, task.workplace, task.robots, task.step, flush=True)
                return task
    raise RuntimeError(f'{tid}: timeout')


def request(cli, item, workplace, robot):
    response = cli.call(WorkRequest, names.WORK_REQUEST, WorkRequest.Request(
        items=[ItemRequest(item=item, count=1)], workplace=workplace, robot_ids=[robot]))
    assert response.accepted, response.message
    return response.task_id


def cleanup(cli, workplace, robot):
    response = cli.call(OpsCommand, names.OPS_COMMAND, OpsCommand.Request(
        command='CLEANUP', workplace=workplace, robot_ids=[robot]))
    assert response.accepted, response.message
    completed(cli, response.task_id)


def main():
    rclpy.init()
    cli = Cli()
    try:
        cli.wait_status(30)
        t1 = request(cli, 'toolbox_A', 'lift_1', 'robot1')
        t2 = request(cli, 'toolbox_A', 'lift_2', 'robot2')
        duplicate = cli.call(WorkRequest, names.WORK_REQUEST, WorkRequest.Request(
            items=[ItemRequest(item='toolbox_A', count=1)], workplace='lift_1'))
        assert not duplicate.accepted
        completed(cli, t1)
        completed(cli, t2)
        cleanup(cli, 'lift_1', 'robot1')
        cleanup(cli, 'lift_2', 'robot2')
        for item, robot in (('stock_box_s', 'robot3'), ('stock_box_l', 'robot3'),
                            ('bulb_box', 'robot1'), ('engine_oil', 'robot1'), ('washer_fluid', 'robot1')):
            completed(cli, request(cli, item, 'lift_1', robot))
            response = cli.call(SetParameters, '/robot1/fake_manip_task_server/set_parameters',
                                SetParameters.Request(parameters=[Parameter(
                                    name='fake_scan_items', value=ParameterValue(
                                        type=ParameterType.PARAMETER_STRING, string_value=item))]))
            assert response.results[0].successful
            cleanup(cli, 'lift_1', 'robot1')
        cli.spin_for(0.5)
        counts = {row.item: row.count for row in cli.status.inventory}
        assert counts['toolbox_A'] == 4 and counts['toolbox_B'] == 4, counts
        print('PASS', counts)
    finally:
        cli.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
