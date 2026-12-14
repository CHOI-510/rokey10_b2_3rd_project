"""Exercise the pinned adapter's SQLite guard using the controller's real schema."""
import importlib.util
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Barrier

from repair_database.db import RepairDB
from repair_database.request_ledger import RequestLedger


def main():
    adapter, out = map(Path, sys.argv[1:])
    spec = importlib.util.spec_from_file_location('ownership', adapter / 'repair_rmf/ownership.py')
    ownership = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ownership)
    db = RepairDB(str(out))
    ledger = RequestLedger(db)
    started = time.time()
    assert ledger.register('test', {'type': 'robot_task_request'}, 'repair:141', 'robot1', 'charge_A')
    assert ledger.claim('test', (1, 2), [0, 0, 3, 3])
    wire = ledger.get('test')['wire_request_id']

    def consume(session=started, pose=(0, 0), target=(1, 2), robot='robot1'):
        return ownership.consume_move_permit(out, wire, robot, session, pose, target, True)

    assert consume(target=(2, 2)) == (False, 'unexpected_move_target')
    assert consume(pose=(-1, 0)) == (False, 'outside_move_partition')
    assert consume(robot='robot2') == (False, 'not_owned_by_control')
    barrier = Barrier(2)

    def contender():
        barrier.wait(timeout=5)
        return consume()

    with ThreadPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(contender) for _ in range(2)]
        results = [job.result(timeout=5) for job in futures]
    assert sorted(results) == [(False, 'no_unused_move_permit'), (True, '')]
    assert consume() == (False, 'no_unused_move_permit')
    assert consume(session=time.time()) == (False, 'not_owned_by_control')
    assert ledger.get('test')['released_at'] is None
    print(json.dumps(dict(claims=2, authorized=1, same_session_replay=False, restarted_session_replay=False)))
    db.close()


if __name__ == '__main__':
    main()
