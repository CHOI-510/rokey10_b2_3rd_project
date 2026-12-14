from types import SimpleNamespace

from repair_control.reservations import Reservations


def test_transport_claim_and_release_are_atomic():
    pair = [SimpleNamespace(id=rid, home=home, location=home)
            for rid, home in [('robot1', 'home1'), ('robot2', 'home2')]]
    reservations = Reservations({'bay': {'places': ['receiving', 'park']}})
    for r in pair:
        assert reservations.try_acquire(r.home, r.id)
    assert reservations.try_acquire('park', 'robot3')
    before = reservations.snapshot()
    assert not reservations.acquire_transport('T001', 'pickup', 'receiving', pair, pair)
    assert reservations.snapshot() == before
    assert reservations.zone_snapshot() == {}

    reservations.release_all('robot3')
    assert reservations.acquire_transport('T001', 'pickup', 'receiving', pair, pair)
    assert reservations.blocker('pickup') == 'T001'
    assert not reservations.try_acquire('park', 'robot3')
    assert not reservations.lock_zones(['bay'], 'lift', pair)[0]

    reservations.release_transport('T001', pair, returned_home=True)
    assert reservations.snapshot() == {'home1': 'robot1', 'home2': 'robot2'}
    assert reservations.zone_snapshot() == {}
    assert reservations.lock_zones(['bay'], 'lift', pair)[0]
    assert not reservations.acquire_transport('T002', 'pickup', 'receiving', pair, pair)
    assert reservations.snapshot() == {'home1': 'robot1', 'home2': 'robot2'}
    assert reservations.zone_snapshot() == {'bay': 'lift'}
