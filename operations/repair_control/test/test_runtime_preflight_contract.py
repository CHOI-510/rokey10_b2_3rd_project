import pytest
pytest.importorskip("sensor_msgs.msg")
pytest.importorskip("rclpy.qos")

import time
from types import SimpleNamespace

from repair_control.clients import RobotHandle
from repair_control.runtime_preflight import RuntimePreflight
from repair_interfaces.msg import RobotState


def gate():
    robot = SimpleNamespace(arm_safe=True, control_override='', holding='', online=lambda: True)
    node = SimpleNamespace(estop=False, detector=SimpleNamespace(cli=SimpleNamespace(service_is_ready=lambda: True)))
    readiness = object.__new__(RuntimePreflight)
    readiness.node, readiness.robot, readiness.timeout = node, robot, 2.0
    readiness.samples = {}
    readiness.drive = None
    readiness.duplicate_move_server = False
    return readiness


def test_allocation_uses_live_robot_readiness_independently():
    first, second = gate(), gate()
    for key in ('localization', 'arm', 'scan'):
        first._sample(key, 1.0, True)
    first.drive = (True, time.monotonic())
    for pressure in (first, second):
        pressure.robot.task_id = ''
        pressure.robot.state = RobotState.WAITING
        pressure.robot.yield_req = False
        pressure.robot.runtime_preflight = pressure
    assert RobotHandle.available(first.robot)
    assert not RobotHandle.available(second.robot)
    first.node.estop = True
    assert not RobotHandle.available(first.robot)


def test_stale_duplicate_ack_and_clock_reset_do_not_restore_readiness():
    device = gate()
    old = time.monotonic() - 5.0
    device.samples['arm'] = (10.0, old, True)
    device._sample('arm', 10.0, True)
    assert device.samples['arm'][1] == old
    device._sample('arm', 1.0, True)
    assert 'arm' in device.reasons()
    device._sample('arm', 1.2, False)
    assert 'arm' in device.reasons()
