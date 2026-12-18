import math
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import Pose, Twist

from repair_navigation import terminal_alignment as alignment


@pytest.mark.parametrize('interruption, expected', [
    (None, 1.0),
    ('position', 1.55),
    ('heading', 1.55),
    ('velocity', 1.55),
    ('tf', 1.55),
    ('odom_position', 1.50),
    ('odom_heading', 1.50),
])
def test_stop_must_hold_continuously(monkeypatch, interruption, expected):
    tick = 0
    settle = alignment.TerminalAlignment.__new__(alignment.TerminalAlignment)
    motion = Twist()
    target = Pose()
    target.orientation.w = 1.
    commands = []

    def sleep(_):
        nonlocal tick
        tick += 50_000_000
        motion.linear.x = .031 if interruption == 'velocity' and tick == 500_000_000 else .006
        after = tick >= 500_000_000
        drift = .011 if interruption == 'odom_position' and after else 0.
        turn = math.radians(1.1) if interruption == 'odom_heading' and after else 0.
        settle.odom = (tick / 1e9, tick, motion, (drift, 0., turn))

    def pose():
        if tick == 500_000_000:
            if interruption == 'tf':
                raise RuntimeError('stale pose')
            if interruption == 'position':
                return .101, 0., 0.
            if interruption == 'heading':
                return .08, 0., math.radians(3.1)
        return .08, 0., math.radians(2.)

    monkeypatch.setattr(alignment, 'time', SimpleNamespace(monotonic=lambda: tick / 1e9, sleep=sleep))
    monkeypatch.setattr(alignment.rclpy, 'ok', lambda: True)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=tick))
    settle.node = SimpleNamespace(get_clock=lambda: clock,
                                  get_logger=lambda: SimpleNamespace(info=lambda _: None))
    settle.publisher = SimpleNamespace(publish=lambda command: commands.append((
        tick, command.linear.x, command.linear.y, command.angular.z)))
    settle.terminal_timeout_sim = 0.
    settle.odom = (0., 0, motion, (0., 0., 0.))
    settle.estimated_pose = pose

    settle.settle(SimpleNamespace(is_cancel_requested=False), target)

    assert tick / 1e9 == pytest.approx(expected)
    assert all(x == y == z == 0. for ns, x, y, z in commands if ns != 500_000_000)


@pytest.mark.parametrize('jitter_m, expected', [
    (0.02, 1.0),
    (0.06, 1.50),
])
def test_raw_amcl_jitter_vs_jump(monkeypatch, jitter_m, expected):
    tick = 0
    settle = alignment.TerminalAlignment.__new__(alignment.TerminalAlignment)
    motion = Twist()
    target = Pose()
    target.orientation.w = 1.

    def sleep(_):
        nonlocal tick
        tick += 50_000_000
        settle.odom = (tick / 1e9, tick, motion, (0., 0., 0.))

    def pose():
        dx = jitter_m if tick >= 500_000_000 else 0.
        return 0.03 + dx, 0., math.radians(1.)

    monkeypatch.setattr(alignment, 'time', SimpleNamespace(monotonic=lambda: tick / 1e9, sleep=sleep))
    monkeypatch.setattr(alignment.rclpy, 'ok', lambda: True)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=tick))
    settle.node = SimpleNamespace(get_clock=lambda: clock,
                                  get_logger=lambda: SimpleNamespace(info=lambda _: None))
    settle.publisher = SimpleNamespace(publish=lambda _command: None)
    settle.terminal_timeout_sim = 0.
    settle.refiner = None
    settle.odom = (0., 0, motion, (0., 0., 0.))
    settle.estimated_pose = pose

    settle.settle(SimpleNamespace(is_cancel_requested=False), target)

    assert tick / 1e9 == pytest.approx(expected)
