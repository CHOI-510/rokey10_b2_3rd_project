from fakes import FakeNode
from repair_interfaces.msg import RobotState

def test_four_robot_state_and_reservations_are_independent():
    node = FakeNode()
    ids = ['robot1', 'robot2', 'robot3', 'robot4']
    assert list(node.robots) == ids
    assert len({id(node.robots[rid]) for rid in ids}) == 4
    states = [RobotState.MOVING, RobotState.FAILED, RobotState.WAITING, RobotState.CHARGING]
    for rid, state in zip(ids, states):
        robot = node.robots[rid]
        robot.state = state
        if rid in ids[:2]:
            robot.task_id = f'T_{rid}'
        assert node.reservations.try_acquire(f'probe_{rid}', rid)
    node.robots['robot1'].location = 'changed_robot1_only'
    assert [node.robots[rid].state for rid in ids] == states
    assert [node.robots[rid].task_id for rid in ids] == [f'T_{ids[0]}', f'T_{ids[1]}', '', '']
    assert [node.robots[rid].location == 'changed_robot1_only' for rid in ids] == [True, False, False, False]
    snapshot = node.reservations.snapshot()
    assert {key: snapshot[key] for key in (f'probe_{rid}' for rid in ids)} == {
        f'probe_{rid}': rid for rid in ids
    }
    chosen = node.allocator.pick(node.robots, 1)
    assert chosen and [robot.id for robot in chosen] == ['robot3']
