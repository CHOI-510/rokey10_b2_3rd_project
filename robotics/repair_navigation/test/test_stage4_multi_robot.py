"""Stage 4 unit tests: multi-robot encounter priorities, 3-robot footprints, and Layer 2/3 integration."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from rclpy.executors import SingleThreadedExecutor

from repair_navigation import move_to_server
from repair_navigation.encounter_coordinator import EncounterCoordinator, LocalGrids, _load_default_footprints
from repair_navigation.encounter_geometry import CostGrid, Footprint, RobotPose, choose_lateral_yield


def test_priority_determines_yielding_robot():
    first = RobotPose('robot1', 0.0, 0.0, 0.0, Footprint(0.52, 0.42))
    second = RobotPose('robot2', 1.8, 0.0, 3.1415926, Footprint(0.52, 0.42))
    grid = CostGrid(-3.0, -3.0, 0.1, 80, 60, [0] * (80 * 60))

    # Equal priority -> deterministic default picks robot1
    c_eq = choose_lateral_yield(first, second, grid, margin=0.10, max_shift=1.6)
    assert c_eq is not None and c_eq.robot_id == 'robot1'

    # robot1 loaded/coop (priority 2) vs robot2 returning empty (priority 0) -> robot2 yields!
    c_pri = choose_lateral_yield(
        first, second, grid, margin=0.10, max_shift=1.6, priorities={'robot1': 2, 'robot2': 0},
    )
    assert c_pri is not None and c_pri.robot_id == 'robot2'


def test_load_default_footprints_includes_robot3_extension():
    fps = _load_default_footprints(['robot1', 'robot2', 'robot3'], 0.0, 0.0)
    assert fps['robot1'] == Footprint(0.52, 0.42)
    assert fps['robot2'] == Footprint(0.52, 0.42)
    assert fps['robot3'].half_length == pytest.approx(0.67)
    assert fps['robot3'].half_width == pytest.approx(0.42)


def test_coordinator_accepts_three_robots():
    import rclpy
    if not rclpy.ok():
        rclpy.init()
    coord = EncounterCoordinator(parameter_overrides=[
        rclpy.Parameter('robots', rclpy.Parameter.Type.STRING_ARRAY, ['robot1', 'robot2', 'robot3']),
        rclpy.Parameter('half_length', rclpy.Parameter.Type.DOUBLE, 0.52),
        rclpy.Parameter('half_width', rclpy.Parameter.Type.DOUBLE, 0.42),
        rclpy.Parameter('safety_verified', rclpy.Parameter.Type.BOOL, True),
    ])
    try:
        assert set(coord.robots) == {'robot1', 'robot2', 'robot3'}
        assert coord.robots['robot1'].footprint == Footprint(0.52, 0.42)
        assert coord.robots['robot3'].footprint.half_length == pytest.approx(0.67)
    finally:
        coord.destroy_node()


def test_sensor_odom_allows_encounter_with_local_escape(monkeypatch):
    from repair_interfaces.action import MoveTo
    robot = Mock()
    robot.node = robot
    robot._local_escape = None
    robot._encounter = Mock()
    robot._alignment.estimated_pose.return_value = (0.0, 0.0, 0.0)
    robot.get_clock().now().to_msg.return_value = Time()
    robot._gate.require_healthy = Mock()
    goal = Mock(is_cancel_requested=False)
    goal.request = MoveTo.Goal(x=1.0, y=2.0, yaw=0.0, mode='FINAL')
    assert move_to_server.MoveToServer._execute(robot, goal).success
    robot._encounter.approach.assert_called_once()


def test_local_grids_normalizes_inflation_and_peer_lidar_while_preserving_walls():
    first = RobotPose('robot2', -1.2, 0.0, 0.0, Footprint(0.52, 0.42))
    second = RobotPose('robot3', 1.2, 0.0, 3.1415926, Footprint(0.67, 0.42))
    ident_tf = SimpleNamespace(
        translation=SimpleNamespace(x=0.0, y=0.0),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )

    # Build a raw uint8 costmap with Nav2 inflation (120) everywhere, peer LiDAR hits (254)
    # on both encountering bodies, and a real south wall (254) at y < -0.75 while north y > 0 is open.
    w, h, res = 80, 60, 0.1
    ox, oy = -4.0, -3.0
    raw = [120] * (w * h)
    for row in range(h):
        for col in range(w):
            x, y = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            if y < -0.75:
                raw[row * w + col] = 254  # real wall on south side
            elif abs(x - first.x) <= 0.52 and abs(y - first.y) <= 0.42:
                raw[row * w + col] = 254  # LiDAR points on first robot
            elif abs(x - second.x) <= 0.67 and abs(y - second.y) <= 0.42:
                raw[row * w + col] = 254  # LiDAR points on second robot

    raw_grid = CostGrid(ox, oy, res, w, h, raw)
    # Without normalization, inflation + peer LiDAR prevent any lateral yield
    assert choose_lateral_yield(first, second, LocalGrids([(raw_grid, ident_tf)]), margin=0.10, max_shift=1.6) is None

    # With ignore_poses normalization, open north side is certified while south wall remains blocked
    choice = choose_lateral_yield(
        first, second,
        LocalGrids([(raw_grid, ident_tf)], ignore_poses=(first, second)),
        margin=0.10, max_shift=1.6,
    )
    assert choice is not None
    assert choice.y > 0.8

    # If a 3rd robot / obstacle (254) also blocks the north bay, yield is still safely rejected
    blocked = list(raw)
    for row in range(h):
        for col in range(w):
            y = oy + (row + 0.5) * res
            if y > 0.75:
                blocked[row * w + col] = 254
    blocked_grid = CostGrid(ox, oy, res, w, h, blocked)
    assert choose_lateral_yield(
        first, second,
        LocalGrids([(blocked_grid, ident_tf)], ignore_poses=(first, second)),
        margin=0.10, max_shift=1.6,
    ) is None


def test_local_grids_certifies_pass_sweep_across_union_of_two_6m_rolling_windows():
    # Two robots 2.2 m apart, each with its own 6m x 6m (±3.0 m) rolling local_costmap.
    # pass_sweep spans ~4.2 m ahead of first, exceeding first's +3.0 m edge,
    # so only the union of first's [-3, +3] and second's [-0.8, +5.2] grids covers it.
    first = RobotPose('robot2', 0.0, 0.0, 0.0, Footprint(0.52, 0.42))
    second = RobotPose('robot3', 2.4, 0.0, 3.1415926, Footprint(0.67, 0.42))
    ident_tf = SimpleNamespace(
        translation=SimpleNamespace(x=0.0, y=0.0),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    g1 = CostGrid(-3.0, -3.0, 0.1, 60, 60, [0] * (60 * 60))
    g2 = CostGrid(-0.6, -3.0, 0.1, 60, 60, [0] * (60 * 60))

    # Single 6m window alone cannot cover the 4.2m pass_sweep -> fail-closed None
    assert choose_lateral_yield(first, second, LocalGrids([(g1, ident_tf)], ignore_poses=(first, second)),
                                margin=0.10, max_shift=1.6) is None
    # Union of both 6m rolling windows covers 100% of pass_sweep and lateral yield -> succeeds!
    choice = choose_lateral_yield(
        first, second,
        LocalGrids([(g1, ident_tf), (g2, ident_tf)], ignore_poses=(first, second)),
        margin=0.10, max_shift=1.6,
    )
    assert choice is not None
