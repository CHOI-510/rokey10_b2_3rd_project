"""TF 위치 freshness: 마지막 TF 를 최신으로 위장하지 않는다."""
from repair_openrmf.tf_pose import TfPose


class Wall:
    t = 100.0

    def __call__(self):
        return self.t


def fresh():
    wall = Wall()
    s = TfPose(wall=wall)
    s.on_clock(10.0)
    s.on_localization('map')
    s.update(9.9, 1.0, 2.0, 0.0)
    return s, wall


def test_fresh_pose():
    assert fresh()[0].get() == (1.0, 2.0, 0.0)


def test_tf_without_localization_is_rejected():
    s = TfPose()
    s.on_clock(10.0)
    s.on_localization('odom')
    s.update(10.0, 1.0, 2.0, 0.0)
    assert s.get() is None and s.stale_reason() == 'not_localized'


def test_old_stamp_against_sim_time_is_stale():
    s, _ = fresh()
    s.on_clock(11.0)
    assert s.stale_reason() == 'tf_stale'


def test_reported_tf_staleness_keeps_sim_and_wall_ages_separate_and_recovers():
    s, wall = fresh()
    wall.t += 0.772
    s.on_clock(10.467)  # age=0.567 sim s, wall_since_tf=0.772 s
    assert s.stale_reason() == 'tf_stale'
    diagnostic = s.diagnostics()
    assert diagnostic['sim_age_sec'] == 0.567
    assert diagnostic['wall_since_tf_sec'] == 0.772

    s.update(10.467, 1.1, 2.0, 0.0)
    assert s.get() == (1.1, 2.0, 0.0)
    assert s.diagnostics()['reason'] == ''


def test_rereading_the_same_transform_does_not_refresh():
    s, wall = fresh()
    wall.t += 2.0
    s.on_clock(10.05)
    s.update(9.9, 1.0, 2.0, 0.0)
    assert s.stale_reason() == 'tf_not_advancing'


def test_stopped_clock():
    s, wall = fresh()
    wall.t += 2.0
    assert s.stale_reason() == 'clock_stopped'


def test_clock_going_back_requires_localization_again():
    s, _ = fresh()
    assert s.on_clock(1.0) and s.stale_reason() == 'not_localized'


def test_repeated_same_clock_value_is_a_stopped_clock():
    s, wall = fresh()
    wall.t += 2.0
    s.on_clock(10.0)
    assert s.stale_reason() == 'clock_stopped'


def test_odom_loss_is_reported_separately_while_tf_is_fresh():
    wall = Wall()
    s = TfPose(wall=wall, require_odom=True)
    s.on_clock(10.0)
    s.on_localization('map')
    s.update(10.0, 1.0, 2.0, 0.0)
    assert s.stale_reason() == 'no_odom' and s.moving()
    s.on_odom(10.0, 0.0, 0.0)
    assert s.get() and not s.moving()
    s.on_clock(11.0)
    s.update(11.0, 1.0, 2.0, 0.0)
    assert s.stale_reason() == 'odom_stale'
    s.on_odom(11.0, 0.0, 0.3)
    assert s.get() and s.moving()
