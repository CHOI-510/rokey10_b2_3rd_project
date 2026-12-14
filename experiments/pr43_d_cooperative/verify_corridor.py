"""Check waypoint continuity without moving the demo robots."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'isaacpjt' / 'repair_shop' / 'coop'))
from leader_follower_ctrl import FormationTransportController


def main():
    ctrl = FormationTransportController()
    ctrl.lock_formation(
        np.array([0., -1.2]), 0., np.array([0., 1.2]), 0.,
        np.array([0.4, -1.0, 0.5]), np.eye(3),
        est_bumper_xy=np.array([0.4, 0.]), est_bumper_v_axis=np.array([1., 0.]),
    )
    place = (np.array([6., 3.]), 1.0)
    baseline = ctrl.plan_waypoints_to_place(*place)
    assert [s['name'] for s in baseline] == [
        'transport_retreat', 'transport_maneuver', 'transport_dock',
    ]
    routed = ctrl.plan_waypoints_to_place(
        *place, corridor_waypoints=[(1., 2., 0.2), (2., 3., None)],
    )
    assert len(routed) == 5
    np.testing.assert_array_equal(routed[1]['c_end'], [1., 2.])
    np.testing.assert_array_equal(routed[2]['c_end'], [2., 3.])
    assert routed[1]['dtheta_end'] == routed[2]['dtheta_end']
    for first, second in zip(routed, routed[1:]):
        np.testing.assert_array_equal(first['c_end'], second['c_start'])
        assert first['dtheta_end'] == second['dtheta_start']
    np.testing.assert_array_equal(baseline[-1]['c_end'], routed[-1]['c_end'])
    assert baseline[-1]['duration_s'] == routed[-1]['duration_s']
    try:
        ctrl.plan_waypoints_to_place(*place, corridor_waypoints=[(float('nan'), 0., None)])
    except ValueError:
        pass
    else:
        raise AssertionError('non-finite corridor was accepted')
    print('PASS: 3 default segments, 5 routed segments, continuous center/yaw, unchanged docking')


if __name__ == '__main__':
    main()
