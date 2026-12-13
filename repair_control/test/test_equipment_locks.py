"""장비 동선 잠금: 정지를 모르면 유지 · 관제를 다시 켜도 복원 · 성공한 명령으로만 해제."""
from fakes import wait_until
from repair_interfaces.msg import EquipmentState
from test_equipment import BAYS, FakeClient, Node

from repair_common.config_loader import load_equipment, load_locations
from repair_control.equipment import EquipmentManager
from repair_control.reservations import Reservations
from repair_database.db import RepairDB


class TimeoutClient(FakeClient):
    """결과를 못 받은 명령 (EquipmentClient 의 시간 초과)."""
    unknown = True


def control(path, **clients):
    node = Node()
    node.db, node.robots = RepairDB(str(path)), {}
    node.reservations = Reservations(load_locations().get('zones'))
    m = EquipmentManager(node, load_equipment(), lambda eid: clients.get(eid) or FakeClient(), BAYS)
    return node, m


def locked(node):
    return set(node.reservations.zone_snapshot().values())


def run(m, eid, op, target=''):
    ok, why = m.command(eid, op, target)
    assert ok, why
    assert wait_until(lambda: not m.items[eid].busy())


def test_lock_is_saved_before_actuation_and_restored_after_restart(tmp_path):
    hold = FakeClient(hold=True)
    node, m = control(tmp_path / 'e.db', forklift=hold)
    assert m.command('forklift', 'goto', m.items['forklift'].ops['goto'][0])[0]
    assert node.db.equipment_locks() == [{'equipment_id': 'forklift', 'zone': 'forklift_area'}]
    node2, m2 = control(tmp_path / 'e.db')                      # 명령 중에 관제가 죽고 다시 켜짐
    assert locked(node2) == {'forklift'} and m2.items['forklift'].state == EquipmentState.FAILED
    hold.release()


def test_unknown_outcome_keeps_the_lock_until_a_command_succeeds(tmp_path):
    client = TimeoutClient(ok=False)
    node, m = control(tmp_path / 'e.db', forklift=client)
    target = m.items['forklift'].ops['goto'][0]
    run(m, 'forklift', 'goto', target)
    assert locked(node) == {'forklift'} and node.db.equipment_locks()
    client.unknown = False                                      # 이번엔 서버가 '실패'를 알려 줌 → 그래도 유지
    run(m, 'forklift', 'goto', target)
    assert locked(node) == {'forklift'}
    client.ok = True
    run(m, 'forklift', 'goto', target)
    assert not locked(node) and not node.db.equipment_locks()


def test_known_failure_releases_as_before(tmp_path):
    node, m = control(tmp_path / 'e.db', forklift=FakeClient(ok=False))
    run(m, 'forklift', 'goto', m.items['forklift'].ops['goto'][0])
    assert not locked(node) and not node.db.equipment_locks()


def test_no_actuation_when_the_lock_cannot_be_saved(tmp_path):
    client = FakeClient()
    node, m = control(tmp_path / 'e.db', forklift=client)
    node.db._exec('DROP TABLE equipment_locks')
    ok, why = m.command('forklift', 'goto', m.items['forklift'].ops['goto'][0])
    assert not ok and '기록' in why and not client.calls and not locked(node)


def test_stop_evidence_keeps_lock_until_database_delete_commits(tmp_path):
    node, manager = control(tmp_path / 'e.db')
    node.db._exec("CREATE TRIGGER fail_unlock BEFORE DELETE ON equipment_locks "
                  "BEGIN SELECT RAISE(ABORT, 'injected unlock failure'); END")
    run(manager, 'forklift', 'home')
    assert locked(node) == {'forklift'} and node.db.equipment_locks()
    node.db._exec('DROP TRIGGER fail_unlock')
    run(manager, 'forklift', 'home')
    assert not locked(node) and not node.db.equipment_locks()
