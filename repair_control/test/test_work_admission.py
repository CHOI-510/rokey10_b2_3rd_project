"""Generated ROS service callbacks with a persistent SQLite file and a Fake runner."""
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier

import pytest
from repair_interfaces import srv

if not hasattr(srv, 'IdempotentWorkRequest'):
    pytest.skip('requires a rebuilt repair_interfaces overlay', allow_module_level=True)

from fakes import FakeNode
from repair_control import control_node
from repair_database.db import RepairDB
from repair_interfaces.msg import ItemRequest
from repair_interfaces.srv import IdempotentWorkRequest, WorkRequest


class AdmissionNode(FakeNode):
    db_warning = ''
    on_work_request = control_node.ControlNode.on_work_request
    on_idempotent_work_request = control_node.ControlNode.on_idempotent_work_request
    _admit_work = control_node.ControlNode._admit_work
    _create_work = control_node.ControlNode._create_work
    _validate = control_node.ControlNode._validate


@pytest.fixture
def starts(monkeypatch):
    calls = []

    class Runner:
        def __init__(self, node, task, robots):
            self.task = task

        def start(self):
            calls.append(self.task.id)

    monkeypatch.setattr(control_node, 'ScenarioRunner', Runner)
    return calls


def request(node, count=1):
    item = next(iter(node.inventory.items))
    return IdempotentWorkRequest.Request(request_id='client-1', items=[ItemRequest(item=item, count=count)])


def submit(node, req):
    return node.on_idempotent_work_request(req, IdempotentWorkRequest.Response())


def test_concurrent_duplicate_conflict_and_restart(tmp_path, starts):
    path = str(tmp_path / 'control.db')
    db = RepairDB(path)
    node = AdmissionNode(db=db)
    req = request(node)
    item = req.items[0].item
    before = node.inventory.items[item]['count']
    barrier = Barrier(2)

    def concurrent_submit():
        barrier.wait(timeout=5)
        return submit(node, req)

    with ThreadPoolExecutor(max_workers=2) as pool:
        replies = [pool.submit(concurrent_submit) for _ in range(2)]
        first, second = [reply.result(timeout=5) for reply in replies]
    assert first == second and first.accepted and starts == [first.task_id]
    assert node.inventory.items[item]['count'] == before - 1
    assert not submit(node, request(node, count=2)).accepted
    db.close()

    with_db = RepairDB(path)
    assert with_db.abort_unfinished() == [first.task_id]
    restarted = AdmissionNode(db=with_db)
    assert submit(restarted, req) == first
    assert starts == [first.task_id] and len(with_db.tasks()) == 1
    with_db.close()


def test_database_failure_rolls_back_admission_task_and_stock(tmp_path, starts):
    db = RepairDB(str(tmp_path / 'control.db'))
    node = AdmissionNode(db=db)
    req = request(node)
    item = req.items[0].item
    before = node.inventory.items[item]['count']
    db._exec("CREATE TRIGGER fail_stock BEFORE UPDATE ON inventory "
             "BEGIN SELECT RAISE(ABORT, 'injected stock failure'); END")
    assert not submit(node, req).accepted
    assert not starts and db.work_request(req.request_id) is None and db.tasks() == []
    assert node.inventory.items[item]['count'] == before
    db._exec('DROP TRIGGER fail_stock')
    assert submit(node, req).accepted
    db.close()


def test_legacy_admission_uses_existing_allocator(tmp_path, starts):
    db = RepairDB(str(tmp_path / 'control.db'))
    node = AdmissionNode(db=db)
    req = WorkRequest.Request(items=request(node).items)
    reply = node.on_work_request(req, WorkRequest.Response())
    assert reply.accepted and starts == [reply.task_id]
    assert db.tasks()[0]['robots']
    assert not db._all('SELECT request_id FROM work_requests')
    db.close()
