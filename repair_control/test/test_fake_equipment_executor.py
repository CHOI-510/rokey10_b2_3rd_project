"""CPU-only ownership and failure boundaries for D10."""
import time

import pytest

from fakes import FakeNode
from repair_common.config_loader import load_equipment
from repair_control.fake_equipment_executor import CATEGORY, FakeEquipmentExecutor
from repair_control.reservations import Reservations
from repair_database.db import RepairDB


class FakeRmf:
    def __init__(self):
        self.requests = []
        self.reply = None
        self.state = ''
        self.owner = ('fake', 'robot1')

    def send(self, payload, request_id=None):
        self.requests.append((payload, request_id))

    def response(self, request_id):
        assert request_id == self.requests[0][1]
        return self.reply

    def status(self, booking):
        return self.state

    def booking_state(self, booking):
        if booking == 'booking' and self.owner:
            return self.state, *self.owner
        return None


class Execution:
    finishes = 0

    def okay(self):
        return True

    def finished(self):
        self.finishes += 1


@pytest.fixture
def fixture(tmp_path):
    with_db = RepairDB(str(tmp_path / 'd10.db'))
    node = FakeNode(db=with_db)
    node.reservations = Reservations(node.locs.get("zones"))
    io = FakeRmf()
    executor = FakeEquipmentExecutor(node, io, load_equipment(), fleet='fake',
                                     authorized_robots={'robot1', 'robot2'}, delay=.1)
    task = executor.submit(node.tasks.default_workplace, 'forklift', 'home')
    yield node, io, executor, task
    with_db.close()


def accept(io, executor):
    io.state = 'underway'
    io.reply = {'success': True, 'state': {'booking': {'id': 'booking'}}}
    executor.tick()


def test_delivery_requires_ack_booking_owner_and_category(fixture):
    node, io, executor, task = fixture
    execution = Execution()
    owner = executor.description
    assert not executor.deliver('booking', CATEGORY, owner, execution, robot_id='robot1')
    accept(io, executor)
    assert not executor.deliver('other', CATEGORY, owner, execution, robot_id='robot1')
    assert not executor.deliver('booking', 'other', owner, execution, robot_id='robot1')
    assert not executor.deliver('booking', CATEGORY, {**owner, 'owner': 'other'}, execution, robot_id='robot1')
    assert not node.db.equipment_locks()
    assert executor.clients['forklift'].starts == 0
    assert not task.finished()


def test_rmf_completion_alone_cannot_report_success(fixture):
    node, io, executor, task = fixture
    accept(io, executor)
    io.state = 'completed'
    assert not executor.deliver('booking', CATEGORY, executor.description, Execution(), robot_id='robot1')
    executor.tick()
    assert task.step == 'FAILED'
    assert node.db.tasks()[0]['state'] == 'FAILED'
    assert executor.clients['forklift'].starts == 0


def test_interlock_rejects_owned_action_without_executing(fixture):
    node, io, executor, task = fixture
    node.reservations.hold_zones(['forklift_area'], 'other')
    accept(io, executor)
    assert executor.deliver('booking', CATEGORY, executor.description, Execution(), robot_id='robot1')
    assert io.requests[-1][0] == {'type': 'cancel_task_request', 'task_id': 'booking'}
    io.state = 'canceled'
    executor.tick()
    assert task.step == 'FAILED'
    assert executor.clients['forklift'].starts == 0
    assert node.reservations.zone_snapshot() == {'forklift_area': 'other'}


def test_missing_rmf_terminal_keeps_uncertainty(fixture):
    _, io, executor, task = fixture
    accept(io, executor)
    executor.deadline = time.monotonic() - 1
    executor.tick()
    assert executor.rmf_unconfirmed
    assert task.step == 'TIMEOUT'
    assert io.requests[-1][0] == {'type': 'cancel_task_request', 'task_id': 'booking'}


def test_cancel_before_delivery_stops_late_acceptance(fixture):
    _, io, executor, task = fixture
    task.cancel_event.set()
    accept(io, executor)
    assert not executor.deliver('booking', CATEGORY, executor.description, Execution(), robot_id='robot1')
    assert io.requests[-1][0] == {'type': 'cancel_task_request', 'task_id': 'booking'}
    io.state = 'canceled'
    executor.tick()
    assert task.step == 'CANCELED'


@pytest.mark.parametrize(('state', 'assignment', 'robot'), [
    ('underway', None, 'robot1'),
    ('queued', ('fake', 'robot1'), 'robot1'),
    ('underway', ('other-fleet', 'robot1'), 'robot1'),
    ('underway', ('fake', 'unapproved'), 'unapproved'),
    ('underway', ('fake', 'robot1'), ''),
    ('failed', ('fake', 'robot1'), 'robot1'),
])
def test_delivery_fails_closed_without_active_authorized_assignment(fixture, state, assignment, robot):
    node, io, executor, task = fixture
    accept(io, executor)
    io.state, io.owner = state, assignment
    assert not executor.deliver('booking', CATEGORY, executor.description, Execution(), robot_id=robot)
    assert executor.execution is None and not task.robot_ids
    assert not node.db._all('SELECT * FROM equipment_log')
    assert not node.db._all("SELECT * FROM tasks WHERE state = 'SUCCESS'")


def test_delivery_after_local_deadline_is_rejected_before_tick(fixture):
    node, io, executor, _ = fixture
    accept(io, executor)
    executor.deadline = time.monotonic() - 1
    assert not executor.deliver('booking', CATEGORY, executor.description, Execution(), robot_id='robot1')
    assert not node.db.equipment_locks()
