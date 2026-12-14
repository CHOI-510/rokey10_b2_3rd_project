"""Read DBs from verify.sh after all ROS processes have exited."""
import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3


EXPECTED = {
    'complete': ('SUCCESS', 'SUCCESS'),
    'failure': ('FAILED', 'FAILED'),
    'delayed': ('SUCCESS', 'SUCCESS'),
    'offline': ('FAILED', None),
    'missing': ('FAILED', 'FAILED'),
    'redelivery': ('SUCCESS', 'SUCCESS'),
    'cancel': ('CANCELED', 'STOPPED'),
    'identity_robot1': ('SUCCESS', 'SUCCESS'),
    'identity_robot2': ('SUCCESS', 'SUCCESS'),
    'duplicate_completion': ('SUCCESS', 'SUCCESS'),
    'offline_during_run': ('SUCCESS', 'SUCCESS'),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    rows = [json.loads(line) for line in (output / 'rmf/measurements.jsonl').read_text().splitlines()]
    assert {row['scenario'] for row in rows} == EXPECTED.keys() and len(rows) == len(EXPECTED)
    for row in rows:
        scenario = row['scenario']
        expected_task, expected_equipment = EXPECTED[scenario]
        db = output / f'rmf/{scenario}.db'
        with closing(sqlite3.connect(db.as_uri() + '?mode=ro', uri=True)) as con:
            task, = con.execute('SELECT state, note, robots, finished_at FROM tasks')
            equipment = con.execute('SELECT result, message, started_at, ended_at FROM equipment_log').fetchall()
            locks = con.execute('SELECT equipment_id, zone FROM equipment_locks').fetchall()
        state, note, robot, finished = task
        assert state == expected_task and robot == row['robot']
        assert f'{row["outcome"]}; booking={row["booking"]}; rmf={row["rmf_status"]};' in note
        assert len(equipment) == row['starts']
        if scenario.startswith('identity_'):
            assert robot == scenario.removeprefix('identity_')
            assert row['rejected_robot'] and row['rejected_robot'] != robot
        assert locks == ([('forklift', 'forklift_area')] if row['reservation_retained'] else [])
        if expected_equipment is None:
            assert not equipment
        else:
            (result, message, started, ended), = equipment
            assert result == expected_equipment and started <= ended <= finished
            if scenario == 'missing':
                assert message == 'TIMEOUT'
        print(json.dumps({'scenario': scenario, 'task_state': state, 'task_note': note,
                          'equipment_result': expected_equipment, 'lock_rows': locks}))


if __name__ == '__main__':
    main()
