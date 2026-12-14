"""RMF 요청 원장 연결: 전송 전 기록 · 한 번만 전송 · 재시작(crash window) 뒤 격리와 조건부 해제."""
import json

import pytest
from fakes import FakeNode
from test_rmf_backend import Io

from repair_common.config_loader import load_locations
from repair_control import rmf_backend
from repair_control.move_backend import make_backend
from repair_control.reservations import RMF_SCHEDULE, Reservations
from repair_database.db import SCHEMA_VERSION, RepairDB
from repair_database.request_ledger import RequestLedger


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    for name, value in (('STILL_SEC', 0.02), ('STOP_CONFIRM_SEC', 0.2), ('POLL', 0.005),
                        ('RESPONSE_SEC', 0.05), ('ORPHAN_WAIT_SEC', 0.2)):
        monkeypatch.setattr(rmf_backend, name, value)


class LedgerIo(Io):
    """send(payload, request_id) · booking id = 요청 id (RMF 직접 태스크와 같다)."""

    def __init__(self, locs, outcome='completed', db=None):
        super().__init__(locs, outcome)
        self.replies, self.labels, self.db, self.phase_at_send = True, {}, db, []
        self.dest = self.xy          # 재시작 직후에는 이번 프로세스가 보낸 목적지가 없다

    def send(self, payload, request_id=None):
        if payload['type'] == 'robot_task_request':
            self.phase_at_send += [r['phase'] for r in self.db._all('SELECT phase FROM rmf_requests '
                                                                    'WHERE wire_request_id=?', (request_id,))]
            super().send(payload)
            return request_id
        super().send(payload)

    def response(self, request_id):
        return {'success': True, 'state': {'booking': {'id': request_id}}} if self.replies else None

    def labeled(self, task_id, label):
        return label in self.labels.get(task_id, ())


BACKENDS = []


def control(path, outcome='completed', **io_changes):
    """관제 한 번 기동. 같은 path 로 다시 부르면 재시작이다 (이전 프로세스는 죽은 것: 파일 잠금 해제)."""
    for old in BACKENDS:
        old.close()
    db = RepairDB(str(path))
    node = FakeNode(db=db)
    node.reservations = Reservations(load_locations().get('zones'))
    node.reservations.try_acquire('charge_A', 'robot1')
    io = LedgerIo(node.locs, outcome, db)
    vars(io).update(io_changes)
    node.mover = rmf_backend.RmfBackend(node, io=io)
    BACKENDS.append(node.mover)
    return node, node.robots['robot1'], io


def rows(node):
    return node.db._all('SELECT * FROM rmf_requests ORDER BY created_at')


def seed(path, phase):
    """지난 실행이 그 지점에서 죽은 상태의 원장."""
    db = RepairDB(str(path))
    ledger = RequestLedger(db)
    ledger.register('k', {'type': 'robot_task_request'}, f'repair:{_domain()}', 'robot1', 'stock')
    if phase != 'new':
        assert ledger.claim('k')
    wire = ledger.get('k')['wire_request_id']
    if phase == 'accepted':
        ledger.acknowledge('k', {'success': True, 'state': {'booking': {'id': wire}}})
    db.close()
    return wire


def _domain():
    import os
    return os.environ.get('ROS_DOMAIN_ID', '0')


def test_row_exists_before_publish_and_is_released_after_arrival(tmp_path):
    node, robot, io = control(tmp_path / 'r.db')
    assert node.mover.go(robot, 'stock')
    assert io.phase_at_send == ['submitting']
    (row,) = rows(node)
    assert row['phase'] == 'terminal' and row['final_status'] == 'completed' and row['released_at']
    assert io.requests()[0]['request']['labels'] == [f'l3-idem-{row["wire_request_id"]}']


def test_no_publish_when_the_ledger_cannot_be_written(tmp_path):
    node, robot, io = control(tmp_path / 'r.db')
    node.db._exec('DROP TABLE rmf_requests')
    assert node.mover.go(robot, 'stock') is False
    assert not io.requests() and not node.reservations.transit


def test_each_logical_move_publishes_once_and_a_claimed_key_cannot_be_claimed_again(tmp_path):
    node, robot, io = control(tmp_path / 'r.db')
    assert node.mover.go(robot, 'stock') and node.mover.go(robot, 'tool_rack')
    assert len(io.requests()) == len(rows(node)) == 2
    assert not node.mover.ledger.claim(rows(node)[0]['request_id'])


def test_crash_before_publish_is_released_without_sending(tmp_path):
    seed(tmp_path / 'r.db', 'new')
    node, robot, io = control(tmp_path / 'r.db')
    assert not node.reservations.transit and rows(node)[0]['final_status'] == 'not_sent' and not io.sent


@pytest.mark.parametrize('phase', ['submitting', 'accepted'])
def test_restart_with_open_request_holds_until_terminal_and_still(tmp_path, phase):
    wire = seed(tmp_path / 'r.db', phase)
    node, robot, io = control(tmp_path / 'r.db', outcome='underway', replies=False)
    assert node.reservations.transit == {'robot1'}
    assert node.reservations.owner['stock'] == 'robot1'
    ok, _ = node.reservations.lock_zones(['lane_lift_1'], 'car_1', [])
    assert not ok
    assert node.mover.go(robot, 'tool_rack') is False and not io.requests()
    assert rows(node)[0]['released_at'] is None
    io.labels[wire], io.states[wire], io.replies = [f'l3-idem-{wire}'], 'canceled', True
    io.outcome = 'completed'
    assert node.mover.go(robot, 'tool_rack')
    # An unacknowledged wire is never used as a guessed cancellation booking.
    if phase == 'submitting':
        assert {'type': 'cancel_task_request', 'task_id': wire} not in io.sent
    assert rows(node)[0]['released_at'] and len(io.requests()) == 1


def test_restart_without_any_evidence_stays_quarantined(tmp_path):
    seed(tmp_path / 'r.db', 'submitting')
    for _ in range(2):                       # 두 번 재시작해도 같다
        node, robot, io = control(tmp_path / 'r.db', outcome='underway', replies=False)
        assert node.mover.go(robot, 'stock') is False and not io.requests()
        assert node.reservations.transit == {'robot1'} and rows(node)[0]['released_at'] is None
        node.db.close()


def test_relay_label_recovers_a_lost_response_after_restart(tmp_path):
    wire = seed(tmp_path / 'r.db', 'submitting')
    node, robot, io = control(tmp_path / 'r.db', outcome='underway', replies=False)
    io.labels[wire], io.states[wire] = [f'l3-idem-{wire}'], 'canceled'
    assert node.mover._confirm_stop(robot, node.mover._unconfirmed['robot1'])
    assert not node.reservations.transit and rows(node)[0]['released_at']


def test_fsm_backend_leaves_the_ledger_alone(tmp_path):
    seed(tmp_path / 'r.db', 'submitting')
    db = RepairDB(str(tmp_path / 'r.db'))
    node = FakeNode(db=db)
    node.mover = make_backend('fsm', node)
    assert node.mover.go(node.robots['robot1'], 'stock') and not node.reservations.transit


def test_only_one_robot_is_in_rmf_transit_at_a_time(tmp_path):
    seed(tmp_path / 'r.db', 'submitting')            # robot1 의 정지 미확인
    node, _, io = control(tmp_path / 'r.db', outcome='underway', replies=False)
    assert not node.reservations.start_transit('robot2')
    assert node.reservations.transit == {'robot1'}
    node.reservations.transit.clear()
    assert node.reservations.start_transit('robot2') and node.reservations.start_transit('robot2')
    assert not node.reservations.start_transit('robot1')


PAYLOAD = {'type': 'robot_task_request', 'robot': 'robot1', 'request': {'category': 'compose'}}


def test_same_key_with_another_payload_or_scope_is_rejected(tmp_path):
    ledger = RequestLedger(RepairDB(str(tmp_path / 'r.db')))
    assert ledger.register('T001:robot1:stock:0', PAYLOAD, 's', 'robot1', 'stock', 'T001')
    assert ledger.register('T001:robot1:stock:0', PAYLOAD, 's', 'robot1', 'stock', 'T001')
    assert not ledger.register('T001:robot1:stock:0', {**PAYLOAD, 'robot': 'robot2'}, 's', 'robot1', 'stock')
    assert not ledger.register('T001:robot1:stock:0', PAYLOAD, 'other', 'robot1', 'stock')
    row = ledger.get('T001:robot1:stock:0')
    assert row['task_id'] == 'T001' and row['booking_id'] is None
    assert row['request_id'] != row['wire_request_id']


def test_two_processes_cannot_both_claim_for_one_robot(tmp_path):
    first = RequestLedger(RepairDB(str(tmp_path / 'r.db')))
    second = RequestLedger(RepairDB(str(tmp_path / 'r.db')))
    first.register('a', PAYLOAD, 's', 'robot1', 'stock')
    second.register('b', PAYLOAD, 's', 'robot1', 'tool_rack')
    assert first.claim('a') and not second.claim('b') and not second.claim('a')
    first.release('a', 'completed')
    assert second.claim('b')


def test_second_control_on_the_same_ledger_cannot_move(tmp_path):
    node, robot, io = control(tmp_path / 'r.db')
    other = FakeNode(db=RepairDB(str(tmp_path / 'r.db')))
    mover = rmf_backend.RmfBackend(other, io=LedgerIo(other.locs, db=other.db))
    assert mover.io is None or mover.ledger is None
    assert mover.go(other.robots['robot1'], 'stock') is False


def test_recreated_database_refuses_rmf_moves(tmp_path):
    db = RepairDB(str(tmp_path / 'r.db'))
    node = FakeNode(db=db)
    node.db_warning = 'DB 파일 손상 → 새로 시작'
    mover = rmf_backend.RmfBackend(node, io=LedgerIo(node.locs, db=db))
    assert mover.go(node.robots['robot1'], 'stock') is False


def test_crash_after_rejection_is_not_quarantined(tmp_path):
    db = RepairDB(str(tmp_path / 'r.db'))
    ledger = RequestLedger(db)
    ledger.register('k', PAYLOAD, f'repair:{_domain()}', 'robot1', 'stock')
    assert ledger.claim('k')
    ledger.acknowledge('k', {'success': False})
    db.close()
    node, _, io = control(tmp_path / 'r.db')
    assert not node.reservations.transit and rows(node)[0]['released_at'] and not io.sent


def test_crash_during_recovery_recovers_again(tmp_path):
    wire = seed(tmp_path / 'r.db', 'submitting')
    node, robot, io = control(tmp_path / 'r.db', outcome='underway', replies=False)
    io.labels[wire] = [f'l3-idem-{wire}']                      # booking 은 찾았지만 아직 종결 전
    assert node.mover.go(robot, 'tool_rack') is False
    assert rows(node)[0]['booking_id'] == wire and rows(node)[0]['released_at'] is None
    node, robot, io = control(tmp_path / 'r.db', outcome='canceled', replies=False)
    assert node.reservations.transit == {'robot1'}
    assert node.mover._confirm_stop(robot, node.mover._unconfirmed['robot1'])
    assert rows(node)[0]['released_at'] and not node.reservations.transit and not io.requests()


def test_v3_ledger_file_gains_the_task_id_column(tmp_path):
    db = RepairDB(str(tmp_path / 'r.db'))
    db._exec('ALTER TABLE rmf_requests DROP COLUMN task_id')
    db._exec('PRAGMA user_version=3')
    db.close()
    db = RepairDB(str(tmp_path / 'r.db'))
    assert db.schema_version == SCHEMA_VERSION
    assert RequestLedger(db).register('k', PAYLOAD, 's', 'robot1', 'stock', 'T001')


def test_replay_of_a_finished_booking_is_cancelled_and_blocks_until_stopped(tmp_path):
    node, robot, io = control(tmp_path / 'r.db')
    assert node.mover.go(robot, 'stock')
    wire = rows(node)[0]['wire_request_id']
    io.states[wire] = 'underway'                      # 원장 밖에서 같은 id 가 다시 전송됨
    io.on_replay(wire)
    assert {'type': 'cancel_task_request', 'task_id': wire} in io.sent
    ok, _ = node.reservations.lock_zones(['lane_lift_1'], 'car_1', [])
    assert not ok
    assert node.mover.go(robot, 'tool_rack') is False and len(io.requests()) == 1
    io.states[wire] = 'canceled'
    assert node.mover.go(robot, 'tool_rack') and not node.reservations.transit


def test_only_a_newer_start_time_counts_as_a_replay():
    io = rmf_backend.RmfIo.__new__(rmf_backend.RmfIo)
    io._tasks, io._labels, io._finished, io._booking_states, seen = {}, {}, {}, {}, []
    io.on_replay = seen.append

    def state(status, start):
        msg = type('M', (), {'data': json.dumps({'booking': {'id': 't'}, 'status': status,
                                                  'unix_millis_start_time': start,
                                                  'assigned_to': {'group': 'fake', 'name': 'robot2'}})})
        io._on_task(msg)
    assert io.booking_state('unknown') is None
    state('underway', 100)
    assert io.booking_state('t') == ('underway', 'fake', 'robot2')
    state('completed', 100)
    assert io.booking_state('t') == ('completed', 'fake', 'robot2')
    state('underway', 100)
    assert io.booking_state('t') is None
    assert not seen
    state('underway', 200)
    assert seen == ['t']
    assert io.booking_state('t') is None


def test_partitioned_transit_keeps_global_equipment_and_recovery_interlocks():
    reservations = Reservations({'aisle': {'rect': [0, 0, 1, 1]}})
    assert reservations.lock_zones(['aisle'], 'forklift', [])[0]
    assert not reservations.start_transit('robot1', 'west')
    reservations.unlock_zones('forklift')
    assert reservations.start_transit('robot1', 'west')
    assert not reservations.start_transit('robot2', 'west')
    assert reservations.start_transit('robot2', 'east')
    assert not reservations.start_transit('robot3')
    assert not reservations.lock_zones(['aisle'], 'forklift', [])[0]
    reservations.hold_transit('robot1')
    reservations.end_transit('robot2')
    assert not reservations.start_transit('robot2', 'east')
    reservations.end_transit('robot1')
    assert reservations.start_transit('robot2', 'east')


def test_negotiated_transit_preserves_equipment_and_uncertain_stop_interlocks():
    reservations = Reservations({'aisle': {'rect': [0, 0, 1, 1]}})
    assert reservations.start_transit('robot1', RMF_SCHEDULE)
    assert not reservations.start_transit('robot2', 'fake_partition')
    assert reservations.start_transit('robot2', RMF_SCHEDULE)
    assert not reservations.lock_zones(['aisle'], 'forklift', [])[0]
    reservations.hold_transit('robot1')
    reservations.end_transit('robot2')
    assert not reservations.start_transit('robot2', RMF_SCHEDULE)
    reservations.end_transit('robot1')
    assert reservations.start_transit('robot2', RMF_SCHEDULE)


def test_partitions_require_clearance_and_every_robot():
    assert rmf_backend._partitions('{"a":[0,0,1,1],"b":[3,0,4,1]}', ['a', 'b'])
    with pytest.raises(ValueError, match='clearance'):
        rmf_backend._partitions('{"a":[0,0,1,1],"b":[2,0,3,1]}', ['a', 'b'])
    with pytest.raises(ValueError, match='one box'):
        rmf_backend._partitions('{"a":[0,0,1,1],"b":[3,0,4,1]}', ['a', 'b', 'c'])


def test_claim_atomically_persists_one_target_bound_permit(tmp_path):
    db = RepairDB(str(tmp_path / 'permit.db'))
    ledger = RequestLedger(db)
    assert ledger.register('key', PAYLOAD, 'scope', 'robot1', 'charge_A')
    assert ledger.claim('key', (-15.5, -7.7), [-16, -8, -15, -7])
    assert not ledger.claim('key', (-12.5, -7.7), [-13, -8, -12, -7])
    permit, = db._all('SELECT * FROM rmf_execution_grants')
    assert permit['wire_request_id'] == ledger.get('key')['wire_request_id']
    assert (permit['x'], permit['y'], permit['consumed_at']) == (-15.5, -7.7, None)
    db.close()


def test_recovery_arrival_keeps_old_reservation_until_release_commits(tmp_path):
    db_path = tmp_path / 'r.db'
    wire = seed(db_path, 'accepted')
    node, robot, io = control(db_path)
    loc = node.locs['locations']['stock']
    io.dest = (loc['x'], loc['y'])
    all_places = {'charge_A': robot.id, 'stock': robot.id}
    node.db._exec("CREATE TRIGGER fail_recovery_release BEFORE UPDATE OF released_at ON rmf_requests "
                  "BEGIN SELECT RAISE(ABORT, 'injected recovery commit failure'); END")
    assert not node.mover._confirm_stop(robot, wire)
    assert node.reservations.snapshot() == all_places and robot.location == ''
    assert node.reservations.transit == {robot.id}
    assert not node.reservations.lock_zones(['lane_lift_1'], 'lift', [])[0]
    node.db._exec('DROP TRIGGER fail_recovery_release')
    assert node.mover._confirm_stop(robot, wire)
    assert rows(node)[0]['released_at'] is not None
    assert node.reservations.snapshot() == {'stock': robot.id} and robot.location == 'stock'
    assert node.reservations.lock_zones(['lane_lift_1'], 'lift', [])[0]


def test_a03_v7_grants_upgrade_without_resetting_consumption(tmp_path):
    import sqlite3

    path = str(tmp_path / 'a03.db')
    with sqlite3.connect(path) as connection:
        connection.executescript("""
            CREATE TABLE rmf_execution_grants (
                wire_request_id TEXT PRIMARY KEY, x REAL NOT NULL, y REAL NOT NULL, consumed_at REAL);
            INSERT INTO rmf_execution_grants VALUES ('old', -15.5, -7.7, 123);
            PRAGMA user_version=7;
        """)
    db = RepairDB(path)
    assert db.schema_version == SCHEMA_VERSION
    assert db._all('SELECT * FROM rmf_execution_grants') == [
        {'wire_request_id': 'old', 'x': -15.5, 'y': -7.7, 'consumed_at': 123.0, 'bounds_json': None}]
    db.close()


def test_publish_exception_keeps_grant_and_transit(tmp_path, monkeypatch):
    node, robot, io = control(tmp_path / 'r.db')

    def fail(*_):
        raise RuntimeError('publisher raised after DDS write')

    monkeypatch.setattr(io, 'send', fail)
    assert not node.mover.go(robot, 'stock')
    row, = rows(node)
    assert row['phase'] == 'uncertain' and row['released_at'] is None
    assert node.db._all('SELECT COUNT(*) n FROM rmf_execution_grants') == [{'n': 1}]
    assert node.reservations.transit == {robot.id}


def test_duplicate_booking_and_rejection_after_spent_grant(tmp_path):
    db = RepairDB(str(tmp_path / 'r.db'))
    ledger = RequestLedger(db)
    for key, rid in [('a', 'robot1'), ('b', 'robot2'), ('c', 'robot3')]:
        assert ledger.register(key, PAYLOAD, 'scope', rid, 'stock')
        assert ledger.claim(key, target=(1., 2.))
    accepted = {'success': True, 'state': {'booking': {'id': 'shared-booking'}}}
    ledger.acknowledge('a', accepted)
    ledger.acknowledge('b', accepted)
    assert ledger.get('a')['booking_id'] == 'shared-booking'
    assert ledger.get('b')['error'] == 'booking_conflict'
    db._exec('UPDATE rmf_execution_grants SET consumed_at=1 WHERE wire_request_id=?',
             (ledger.get('c')['wire_request_id'],))
    ledger.acknowledge('c', {'success': False})
    assert ledger.get('c')['error'] == 'rejection_after_execution'
    assert ledger.get('c')['released_at'] is None
    db.close()


def test_cancel_transport_failure_still_tries_local_action(tmp_path, monkeypatch):
    node, robot, io = control(tmp_path / 'r.db', outcome='underway')
    attempts = []

    def fail(*_):
        raise RuntimeError('cancel transport failed')

    monkeypatch.setattr(io, 'send', fail)
    monkeypatch.setattr(io, 'cancel_motion', attempts.append)
    node.mover._request_stop(robot.id, 'booking')
    assert attempts == [robot.id]


def test_old_action_status_cannot_clear_new_goal():
    from types import SimpleNamespace

    def state(token, status):
        return SimpleNamespace(status=status, goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=bytes([token])*16)))

    io = rmf_backend.RmfIo.__new__(rmf_backend.RmfIo)
    io._active, io._goal_status = {}, {}
    io._on_status('robot1', SimpleNamespace(status_list=[state(1, 2), state(2, 2)]))
    io._on_status('robot1', SimpleNamespace(status_list=[state(1, 5)]))
    assert io.action_active('robot1')
    io._on_status('robot1', SimpleNamespace(status_list=[state(2, 4), state(1, 2)]))
    assert not io.action_active('robot1')
