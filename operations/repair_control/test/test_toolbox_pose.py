import threading
import time
from types import SimpleNamespace as NS

import pytest

from repair_control.scenario_fsm import Aborted, Cancelled, ScenarioRunner
from repair_control.toolbox_pose import ToolboxPose, wait_for_pose


def transform(sec, x):
    return NS(header=NS(stamp=NS(sec=sec, nanosec=0)),
              transform=NS(translation=NS(x=x, y=0., z=0.),
                           rotation=NS(x=0., y=0., z=0., w=1.)))


class NoTransform(Exception):
    pass


def setup_scan(samples):
    samples = iter(samples)

    def lookup(map_frame, base_frame, _time):
        assert (map_frame, base_frame) == ('map', 'base_link')
        value = next(samples, None)
        if value is None:
            raise NoTransform
        return value

    tf = ToolboxPose.__new__(ToolboxPose)
    tf._buffers = {'robot1': NS(lookup_transform=lookup)}
    tf._lock = threading.Lock()
    tf._sim_ns = 10_000_000_000
    tf._clock_advanced = time.monotonic()
    tf._time = lambda: None
    tf._lookup_error = NoTransform
    calls = []
    pose = NS(pose=NS(position=NS(x=2., y=0.), orientation=NS(z=0., w=1.)))
    robot = NS(id='robot1', arm_safe=True, pick=lambda item, p: calls.append(('pick', p.pose.position.x)) or True)
    runner = ScenarioRunner.__new__(ScenarioRunner)
    runner.task = NS(toolbox_slots={})
    runner.node = NS(estop=False, toolbox_pose=tf,
                     detector=NS(detect=lambda *a, **k: calls.append('scan') or pose),
                     mover=NS(go=lambda *a: calls.append('approach') or True))
    runner.log = NS(info=lambda *a, **k: None, warn=lambda *a, **k: None)
    runner._check = lambda: None
    return runner, robot, calls


def test_scan_and_approach_use_current_tf_without_amcl_messages():
    runner, robot, calls = setup_scan([transform(10, 5.), transform(10, 6.)])
    assert runner._toolbox_scan_pick(robot, 'toolbox_A', 'tool_rack')
    assert calls == ['scan', 'approach', ('pick', 1.)]


@pytest.mark.parametrize('sample', [None, transform(9, 5.)], ids=['missing', 'stale'])
@pytest.mark.parametrize('after_approach', [False, True])
def test_missing_or_stale_pose_blocks_next_action(sample, after_approach, monkeypatch):
    def retry(lookup, check):
        return wait_for_pose(lookup, check, attempts=3, sleep=lambda _: None)

    monkeypatch.setattr('repair_control.scenarios.toolbox_supply.wait_for_pose', retry)
    samples = ([transform(10, 5.)] if after_approach else []) + [sample] * 3
    runner, robot, calls = setup_scan(samples)
    assert not runner._toolbox_scan_pick(robot, 'toolbox_A', 'tool_rack')
    assert calls == (['scan', 'approach'] if after_approach else [])


@pytest.mark.parametrize('estop', [False, True], ids=['cancel', 'estop'])
def test_interruption_while_waiting_blocks_scan(estop, monkeypatch):
    runner, robot, calls = setup_scan([None, transform(10, 5.)])

    def cancel():
        raise Cancelled()

    def interrupt(_):
        if estop:
            runner.node.estop = True
        else:
            runner._check = cancel

    monkeypatch.setattr('repair_control.scenarios.toolbox_supply.wait_for_pose',
                        lambda lookup, check: wait_for_pose(lookup, check, sleep=interrupt))
    with pytest.raises(Aborted if estop else Cancelled):
        runner._toolbox_scan_pick(robot, 'toolbox_A', 'tool_rack')
    assert not calls


def test_pose_can_arrive_on_retry():
    values = iter([None, (1., 2., 0.)])
    assert wait_for_pose(lambda: next(values), lambda: None, sleep=lambda _: None) == (1., 2., 0.)
