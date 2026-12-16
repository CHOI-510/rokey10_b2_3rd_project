"""로봇별 Recovery 가드와 기존 소환 위임의 CPU/Fake 회귀."""
from fakes import FakeNode
from repair_interfaces.msg import RobotState

from repair_control.robot_recovery import recover_robot


def rig():
    node = FakeNode()
    robot = node.robots['robot1']
    robot.state = RobotState.FAILED
    robot.arm_safe = False
    robot.online = lambda: True
    node.summon_calls = []
    def summon(rid, loc):
        node.summon_calls.append((rid, loc))
        robot.arm_safe = True  # ControlNode.summon: 가드 통과 후 작업자 확인으로 팔 주행 가드 해제
        return True, f'{rid} → {loc}'
    node.summon = summon
    return node, robot


def test_recovery_requires_explicit_physical_confirmation_without_side_effects():
    node, robot = rig()
    accepted, message = recover_robot(node, robot.id, robot.home, False)
    assert not accepted and '확인' in message
    assert not node.summon_calls and not robot.arm_safe


def test_recovery_only_accepts_failed_idle_online_unquarantined_robot():
    node, robot = rig()
    robot.state = RobotState.WAITING
    assert not recover_robot(node, robot.id, robot.home, True)[0]
    robot.state = RobotState.FAILED
    robot.task_id = 'T123'
    assert not recover_robot(node, robot.id, robot.home, True)[0]
    robot.task_id = ''
    robot.control_override = 'QUARANTINED'
    assert not recover_robot(node, robot.id, robot.home, True)[0]
    robot.control_override = ''
    robot.holding = 'bonnet'
    assert not recover_robot(node, robot.id, robot.home, True)[0]
    robot.holding = ''
    robot.online = lambda: False
    assert not recover_robot(node, robot.id, robot.home, True)[0]
    assert not node.summon_calls and not robot.arm_safe


def test_recovery_refuses_estop_and_invalid_destination():
    node, robot = rig()
    node.estop = True
    assert not recover_robot(node, robot.id, robot.home, True)[0]
    node.estop = False
    assert not recover_robot(node, robot.id, 'unknown_place', True)[0]
    assert not node.summon_calls and not robot.arm_safe


def test_recovery_uses_existing_summon_after_checks_and_restores_arm_gate():
    node, robot = rig()
    accepted, message = recover_robot(node, robot.id, robot.home, True)
    assert accepted and message == 'robot1 → ' + robot.home
    assert node.summon_calls == [(robot.id, robot.home)]
    assert robot.arm_safe


def test_recovery_does_not_clear_state_if_existing_summon_refuses():
    node, robot = rig()
    node.summon = lambda *_: (False, 'RMF 거절')
    accepted, message = recover_robot(node, robot.id, robot.home, True)
    assert not accepted and message == 'RMF 거절'
    assert robot.state == RobotState.FAILED


def test_rmf_contract_checks_graph_then_delegates_to_existing_move_path():
    """Desktop fleet adapter is external: mock its graph gate; Recovery must call only Summon."""
    node, robot = rig()
    node.mover = type('MockRmfContract', (), {
        'name': 'rmf', 'can_go': lambda self, location: location == robot.home,
    })()
    assert not recover_robot(node, robot.id, 'not_in_fleet_graph', True)[0]
    assert not node.summon_calls
    assert recover_robot(node, robot.id, robot.home, True)[0]
    assert node.summon_calls == [(robot.id, robot.home)]
