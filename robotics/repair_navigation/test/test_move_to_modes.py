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


def test_charge_route_uses_central_freshness_budget(monkeypatch):
    from geometry_msgs.msg import PoseStamped
    from repair_navigation import charge_return

    monkeypatch.setenv('REPAIR_TIMING_PROFILE', 'gui_60hz')
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=5_000_000_000)),
        get_logger=lambda: SimpleNamespace(warning=lambda *_args, **_kwargs: None),
    )
    dest = PoseStamped()
    route = charge_return.ChargeRoute(node, [(12.69, 0.05, 0.0)], dest, 'charge_return.xml', radius=0.65)

    def make_feedback(sec, nanosec, x, y):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp.sec = sec
        pose.header.stamp.nanosec = nanosec
        pose.pose.position.x = x
        pose.pose.position.y = y
        return SimpleNamespace(feedback=SimpleNamespace(current_pose=pose))

    # Stale beyond gui_60hz 2.0s budget is rejected.
    route.feedback(make_feedback(2, 500_000_000, 12.69, 0.05))
    assert not route.passed()

    # Sample with 0.8s TF lag is accepted under gui_60hz budget (and nav2 transform_tolerance).
    route.feedback(make_feedback(4, 200_000_000, 12.69, 0.05))
    assert route.passed()


def test_charge_return_stages_at_wait_and_restores_forward_controller(monkeypatch):
    robot = Mock()
    robot.node = robot
    robot._encounter = None
    robot._local_escape = None
    robot._alignment.estimated_pose.return_value = (-7.15, -1.54, 3.14)
    robot.get_clock().now().to_msg.return_value = Time()
    robot._gate.require_healthy = Mock()
    selected = []
    robot._select_controller = selected.append
    goal = Mock(is_cancel_requested=False)
    goal.request = MoveTo.Goal(x=-3.5, y=-8.4, yaw=1.571, mode='FINAL')
    staged = []
    monkeypatch.setattr(
        move_to_server,
        '_approach_single_pose',
        lambda _srv, _gh, wp_goal, *_args: staged.append(
            (wp_goal.pose.pose.position.x, wp_goal.pose.pose.position.y)
        ),
    )
    route_calls = []
    robot._run_waypoint_leg = lambda _gh, _g, wps, *_args: route_calls.append(list(wps))
    assert move_to_server.MoveToServer._execute(robot, goal).success
    assert staged == [(-3.5, -6.8)]
    assert len(route_calls) == 1
    assert selected == ['FollowPathReverse', 'FollowPath']


def test_charger_departure_adds_straight_out_wait_waypoint():
    from repair_common.config_loader import load_locations
    from repair_navigation import charge_return

    target = SimpleNamespace(x=4.80, y=-5.60, yaw=-1.571)
    waypoints, is_charge = charge_return.route_waypoints(target, (-6.00, -8.40, 1.571), load_locations())
    assert not is_charge
    assert waypoints == [(-6.0, -6.8, 1.571)]
