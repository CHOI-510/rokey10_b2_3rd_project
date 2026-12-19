"""Stage 4 unit tests: multi-robot encounter priorities, 3-robot footprints, and Layer 2/3 integration."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from rclpy.executors import SingleThreadedExecutor

from repair_navigation import move_to_server
from repair_navigation.encounter_coordinator import EncounterCoordinator, _load_default_footprints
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
