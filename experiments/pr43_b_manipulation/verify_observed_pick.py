"""Check camera-goal validation and that Isaac queues the observed pose for the #43 physical grasp."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

from repair_manipulator.observed_pick import observed_pick_command

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'isaacpjt' / 'repair_shop'))
from arm_link import ArmLink


def main():
    header = NS(frame_id='robot1/base_link', stamp=NS(sec=10, nanosec=50))
    pose = NS(header=header, pose=NS(
        position=NS(x=0.5, y=0.0, z=0.7),
        orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
    ))

    def encode(item='tool_set_a', robot='robot1', now=11 * 10**9):
        return observed_pick_command(item, pose, robot, now, max_age_s=2.0)

    command = encode()
    assert command == 'pick_cv tool_set_a 10 50 0.5 0.0 0.7 0.0 0.0 0.0 1.0'
    for fn, reason in (
        (lambda: encode(item='tool set a'), 'invalid_item'),
        (lambda: encode(robot='robot2'), 'wrong_pose_frame'),
        (lambda: encode(now=13 * 10**9), 'stale_or_future_observation'),
        (lambda: encode(now=10**9), 'stale_or_future_observation'),
    ):
        try:
            fn()
        except ValueError as exc:
            assert str(exc) == reason
        else:
            raise AssertionError(reason)
    pose.pose.orientation.w = math.nan
    try:
        encode()
    except ValueError as exc:
        assert str(exc) == 'nonfinite_pose'
    else:
        raise AssertionError('nonfinite_pose')
    pose.pose.orientation.w = 1.0
    command = encode()
    replies = []
    link = NS(reply=lambda *args: replies.append(args), _seen=set(), _queue=[])
    ArmLink._on_cmd(link, NS(data=f'session-1 {command}'))
    assert replies == []
    assert len(link._queue) == 1
    cid, op, item, cv_pose = link._queue[0]
    assert (cid, op, item) == ('session-1', 'pick', 'tool_set_a')
    assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(cv_pose, (0.5, 0.0, 0.7, 0.0)))
    print('PASS observation validation and handoff to the #43 physical grasp queue')

if __name__ == '__main__':
    main()
