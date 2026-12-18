from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from rclpy.action import GoalResponse
from repair_interfaces.action import MoveTo

from repair_navigation import move_to_server
from repair_navigation import terminal_alignment


@pytest.mark.parametrize(('mode', 'completion'), [
    ('', 'settle'), ('FINAL', 'settle'), ('TRANSIT', None), ('WAIT', 'wait_until_stopped'),
])
def test_modes_share_nav2_and_gate(monkeypatch, mode, completion):
    robot = Mock()
    robot.node = robot
    robot._encounter = None
    robot._local_escape = None
    robot._alignment.estimated_pose.return_value = (0.0, 0.0, 0.0)
    robot.get_clock().now().to_msg.return_value = Time()
    robot._gate.require_healthy = Mock()
    goal = Mock(is_cancel_requested=False)
    goal.request = MoveTo.Goal(x=1., y=2., yaw=.2, mode=mode)
    nav_goal = Mock(accepted=True)
    def result(_future, _goal, timeout, check):
        check()
        return nav_goal if timeout == 5. else SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)
    monkeypatch.setattr(move_to_server, 'wait_for_result', result)

    assert move_to_server.MoveToServer._execute(robot, goal).success
    robot.nav.send_goal_async.assert_called_once()
    goal.succeed.assert_called_once()
    robot._gate.stop.assert_called_once()
    robot._alignment.stop.assert_called_once()
    for name in ('settle', 'wait_until_stopped'):
        assert getattr(robot._alignment, name).call_count == int(name == completion)


def test_unknown_mode_rejected_before_drive_acquisition():
    robot = Mock()
    goal = MoveTo.Goal(x=1., y=2., yaw=.2, mode='transit')
    assert move_to_server.MoveToServer._accept(robot, goal) == GoalResponse.REJECT
    robot._motion_slot.acquire.assert_not_called()
    robot._gate.begin.assert_not_called()


@pytest.mark.parametrize(('scenario', 'expected'), [('stopped', 1.0), ('moving_once', 1.55), ('stale', None)])
def test_wait_uses_fresh_continuous_odom_without_scan(monkeypatch, scenario, expected):
    tick = 0
    alignment = terminal_alignment.TerminalAlignment.__new__(terminal_alignment.TerminalAlignment)
    motion = Twist()
    alignment.stop = Mock()
    alignment.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=tick)))
    alignment.odom = (0., 0, motion, (0., 0., 0.))

    def sleep(_):
        nonlocal tick
        tick += 50_000_000
        if scenario == 'stale':
            return
        motion.linear.x = .04 if scenario == 'moving_once' and tick == 500_000_000 else .0
        alignment.odom = (tick/1e9, tick, motion, (0., 0., 0.))

    monkeypatch.setattr(terminal_alignment, 'time',
                        SimpleNamespace(monotonic=lambda: tick/1e9, sleep=sleep))
    monkeypatch.setattr(terminal_alignment.rclpy, 'ok', lambda: True)
    goal = SimpleNamespace(is_cancel_requested=False)
    if expected is None:
        with pytest.raises(RuntimeError, match='continuous odometry stop'):
            alignment.wait_until_stopped(goal)
    else:
        alignment.wait_until_stopped(goal)
        assert tick / 1e9 == expected
    alignment.stop.assert_called()
