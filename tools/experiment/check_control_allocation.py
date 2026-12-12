"""Live ROS Fake allocation, headless Qt, and independent SQLite assertions."""

import argparse
import json
import os
from pathlib import Path
import sqlite3
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from repair_interfaces.msg import ItemRequest, RobotState, TaskState
from repair_interfaces.srv import Summon, TaskCancel, WorkDone, WorkRequest
from repair_gui.worker_gui import GuiNode, MainWindow, QtWidgets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['partial', 'full'])
    args = parser.parse_args()
    app = QtWidgets.QApplication([])
    rclpy.init(args=[])
    gui = GuiNode()
    window = MainWindow(gui)
    window.show()

    def wait(predicate, description, seconds=60):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(gui, timeout_sec=0.05)
            app.processEvents()
            result = predicate()
            if result:
                return result
        raise AssertionError(f'timeout: {description}')

    def call(kind, endpoint, request):
        client = gui.create_client(kind, endpoint)
        try:
            wait(client.service_is_ready, endpoint, 8)
            future = client.call_async(request)
            wait(future.done, endpoint, 8)
            return future.result()
        finally:
            gui.destroy_client(client)

    def request(workplace, items, robots=()):
        reply = call(WorkRequest, '/work/request', WorkRequest.Request(
            workplace=workplace, items=[ItemRequest(item=item, count=1) for item in items],
            robot_ids=list(robots)))
        print(f'{workplace}: accepted={reply.accepted} {reply.message}', flush=True)
        return reply

    def set_number(robot, node, name, value):
        reply = call(SetParameters, f'/{robot}/{node}/set_parameters', SetParameters.Request(
            parameters=[Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=value))]))
        assert all(result.successful for result in reply.results), reply

    def robots():
        return {r.robot_id: r for r in gui.status.robots} if gui.status else {}

    def task(task_id, state):
        return next((t for t in gui.status.tasks if t.task_id == task_id and t.state == state), None)

    def check_db(expected):
        location = Path(os.environ['EXPERIMENT_RUN_DIR'], 'control.sqlite')
        with sqlite3.connect(location.as_uri() + '?mode=ro', uri=True) as db:
            states = dict(db.execute('select task_id,state from tasks'))
            assert all(states.get(task_id) == state for task_id, state in expected.items()), states
            assert db.execute('pragma quick_check').fetchone() == ('ok',)
            data = {'states': states, 'links': db.execute(
                'select task_id,robot_id from task_robots order by task_id,robot_id').fetchall(),
                'transitions': db.execute(
                    'select task_id,requested_at,assisting_at,finished_at from tasks order by task_id').fetchall(),
                'steps': db.execute('select robot_id,ok,count(*) from task_steps group by robot_id,ok').fetchall(),
                'waits': db.execute('select robot_id,location,outcome from waits').fetchall()}
            location.with_name('db_summary.json').write_text(json.dumps(data, indent=2) + '\n')
            return data

    try:
        ids = [f'robot{i}' for i in range(1, 5)]
        def ready():
            if sorted(robots()) != ids:
                return False
            live = [r for r in ids if robots()[r].state != RobotState.OFFLINE]
            return live == (ids[:2] if args.mode == 'partial' else ids)

        wait(ready, 'expected ROS action readiness', 25)
        window.refresh()
        assert [window.robot_table.item(i, 0).text() for i in range(4)] == ids
        print('Qt offscreen table rendered four live ROS rows', flush=True)

        if args.mode == 'partial':
            assert all(window.robot_table.item(i, 1).text() == '연결 없음' for i in (2, 3))
            assert robots()['robot4'].battery < 40.0
            assert not request('lift_1', ['part_A'], ['robot3']).accepted
            assert not request('lift_1', ['part_A'], ['robot4']).accepted
        for robot in (ids[:2] if args.mode == 'partial' else ids):
            set_number(robot, 'fake_move_to_server', 'speed', 30.0)
            set_number(robot, 'fake_pick_place_server', 'duration', 0.1)
        before = {rid: (r.x, r.y) for rid, r in robots().items()}
        first = request('lift_1', ['part_A', 'driver'])
        assert first.accepted
        assert not request('lift_1', ['driver']).accepted
        second = request('lift_2', ['part_A', 'driver'])
        if args.mode == 'partial':
            assert not second.accepted
            assert not any(robots()[rid].task_id for rid in ids[2:])
            assert call(TaskCancel, '/work/cancel', TaskCancel.Request(task_id=first.task_id)).accepted
            wait(lambda: task(first.task_id, TaskState.CANCELED), 'partial cancellation')
            check_db({first.task_id: 'CANCELED'})
        else:
            assert second.accepted
            a = wait(lambda: task(first.task_id, TaskState.ASSISTING), 'lift_1 assisting')
            b = wait(lambda: task(second.task_id, TaskState.ASSISTING), 'lift_2 assisting')
            assert list(a.robots) == ids[:2] and list(b.robots) == ids[2:], (a.robots, b.robots)
            parks = [robots()[rid].location for rid in ids]
            assert len(set(parks)) == 4 and all('_park_' in loc for loc in parks), parks
            assert all((robots()[rid].x, robots()[rid].y) != before[rid] for rid in ids)
            window.refresh()
            assert window.task_table.rowCount() >= 2
            for job in (first, second):
                assert call(WorkDone, '/work/done', WorkDone.Request(task_id=job.task_id)).accepted
            for job in (first, second):
                wait(lambda: task(job.task_id, TaskState.SUCCESS), f'{job.task_id} success')
            set_number('robot1', 'fake_move_to_server', 'fail_rate', 1.0)
            bad = request('lift_1', ['part_A'], ['robot1'])
            assert bad.accepted
            wait(lambda: task(bad.task_id, TaskState.FAILED), 'movement failure')
            assert robots()['robot1'].state == RobotState.FAILED
            assert any(loc.robot_id == 'robot1' and loc.name == 'stock'
                       for loc in gui.status.locations)
            print('Failed movement retained stock reservation pending explicit recovery', flush=True)
            set_number('robot1', 'fake_move_to_server', 'fail_rate', 0.0)
            recovered = call(Summon, '/robot/summon', Summon.Request(
                robot_id='robot1', location='charge_A'))
            assert recovered.accepted, recovered
            wait(lambda: robots()['robot1'].location == 'charge_A'
                 and robots()['robot1'].state == RobotState.CHARGING
                 and not any(loc.robot_id == 'robot1' and loc.name == 'stock'
                             for loc in gui.status.locations), 'summon recovery and release')
            next_job = request('lift_1', ['part_A'])
            assert next_job.accepted
            assert call(TaskCancel, '/work/cancel', TaskCancel.Request(task_id=next_job.task_id)).accepted
            wait(lambda: task(next_job.task_id, TaskState.CANCELED), 'cancel after failure')
            saved = check_db({first.task_id: 'SUCCESS', second.task_id: 'SUCCESS',
                              bad.task_id: 'FAILED', next_job.task_id: 'CANCELED'})
            assert set(row[1] for row in saved['links']) == set(ids)
        print('Control and offscreen Qt assertions passed', flush=True)
    finally:
        window.close()
        gui.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
