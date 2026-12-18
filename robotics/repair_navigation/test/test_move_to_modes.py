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


def test_two_stage_charger_return_stages_at_wait_before_reverse_dock(monkeypatch):
    from pathlib import Path
    from repair_common.config_loader import load_locations, location_xyyaw

    locs = load_locations()
    pkg_root = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(move_to_server, 'get_package_share_directory', lambda _: str(pkg_root))

    def run_case(current_xy, charge_name):
        from geometry_msgs.msg import PoseStamped

        cx, cy, cyaw = location_xyyaw(locs, charge_name)
        wx, wy, _ = location_xyyaw(locs, f'{charge_name}_wait')
        robot = Mock()
        robot.node = robot
        robot._encounter = None
        robot._local_escape = None
        stamp = Time(sec=1, nanosec=0)
        robot.get_clock.return_value.now.return_value = SimpleNamespace(
            nanoseconds=1_000_000_000, to_msg=lambda: stamp)
        robot._gate.require_healthy = Mock()
        robot._alignment.estimated_pose.return_value = (current_xy[0], current_xy[1], 0.0)
        goal = Mock(is_cancel_requested=False)
        goal.request = MoveTo.Goal(x=cx, y=cy, yaw=cyaw, mode='TRANSIT')
        nav_goal = Mock(accepted=True)
        nav_calls, through_calls = [], []
        robot.nav.send_goal_async = lambda g, feedback_callback=None: nav_calls.append(
            (round(g.pose.pose.position.x, 3), round(g.pose.pose.position.y, 3))) or Mock()

        def fake_through(g, feedback_callback=None):
            through_calls.append([(round(p.pose.position.x, 3), round(p.pose.position.y, 3)) for p in g.poses])
            if feedback_callback is not None:
                for p in g.poses[:-1]:
                    fb_pose = PoseStamped()
                    fb_pose.header.frame_id = 'map'
                    fb_pose.header.stamp = stamp
                    fb_pose.pose = p.pose
                    feedback_callback(SimpleNamespace(feedback=SimpleNamespace(current_pose=fb_pose)))
            return Mock()

        robot.nav_through.send_goal_async = fake_through

        def result(_future, _goal, timeout, check, **_kwargs):
            check()
            return nav_goal if timeout == 5. else SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)
        monkeypatch.setattr(move_to_server, 'wait_for_result', result)

        assert move_to_server.MoveToServer._execute(robot, goal).success
        robot._alignment.settle.assert_called_once()
        return nav_calls, through_calls, (round(wx, 3), round(wy, 3)), (round(cx, 3), round(cy, 3))

    # Corridor -> charge_A: two nav_to_pose legs (wait -> dock), zero nav_through
    nav_calls, through_calls, wait_xy, dock_xy = run_case((0.0, -3.0), 'charge_A')
    assert through_calls == []
    assert nav_calls == [wait_xy, dock_xy]

    # Upper lift_2_tray -> charge_C: sequential nav_to_pose (lift_2_wait -> charge_C_wait -> charge_C), zero nav_through
    nav_calls, through_calls, wait_xy, dock_xy = run_case((12.587, 1.527), 'charge_C')
    l2_wx, l2_wy, _ = location_xyyaw(locs, 'lift_2_wait')
    assert through_calls == []
    assert nav_calls == [(round(l2_wx, 3), round(l2_wy, 3)), wait_xy, dock_xy]


def test_corridor_waypoint_uses_sequential_nav_and_early_handoff(monkeypatch):
    from geometry_msgs.msg import PoseStamped
    from repair_common.config_loader import load_locations, location_xyyaw

    locs = load_locations()
    rx, ry, _ = location_xyyaw(locs, 'refuge_west')
    tx, ty, tyaw = location_xyyaw(locs, 'toolbox_scan')

    robot = Mock()
    robot.node = robot
    robot._encounter = None
    robot._local_escape = None
    stamp = Time(sec=1, nanosec=0)
    robot.get_clock.return_value.now.return_value = SimpleNamespace(
        nanoseconds=1_000_000_000, to_msg=lambda: stamp)
    robot._gate.require_healthy = Mock()
    robot._alignment.estimated_pose.return_value = (rx, ry, 0.0)
    goal = Mock(is_cancel_requested=False)
    goal.request = MoveTo.Goal(x=tx, y=ty, yaw=tyaw, mode='TRANSIT')

    nav_calls, through_calls, canceled_corridor = [], [], []

    def send_nav(g, feedback_callback=None):
        px = round(g.pose.pose.position.x, 3)
        py = round(g.pose.pose.position.y, 3)
        nav_calls.append((px, py))
        if len(nav_calls) == 1 and feedback_callback is not None:
            fb_pose = PoseStamped()
            fb_pose.header.frame_id = 'map'
            fb_pose.header.stamp = stamp
            fb_pose.pose.position.x = -5.6
            fb_pose.pose.position.y = 0.65
            feedback_callback(SimpleNamespace(feedback=SimpleNamespace(current_pose=fb_pose)))
        return {'index': len(nav_calls)}

    robot.nav.send_goal_async = send_nav
    robot.nav_through.send_goal_async = lambda g, feedback_callback=None: through_calls.append(g) or Mock()

    class _GoalHandle:
        def __init__(self, idx):
            self.accepted = True
            self.idx = idx

        def get_result_async(self):
            return ('result', self.idx)

        def cancel_goal_async(self):
            canceled_corridor.append(self.idx)
            return ('cancel', self.idx)

    def fake_wait(future, _goal, timeout, check=None, stop_when=None):
        if check is not None:
            check()
        if isinstance(future, dict):
            return _GoalHandle(future['index'])
        if stop_when is not None and stop_when():
            return None
        return SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)

    monkeypatch.setattr(move_to_server, 'wait_for_result', fake_wait)

    assert move_to_server.MoveToServer._execute(robot, goal).success
    assert through_calls == []
    assert nav_calls == [(-5.8, -0.02), (round(tx, 3), round(ty, 3))]
    assert canceled_corridor == [1]
