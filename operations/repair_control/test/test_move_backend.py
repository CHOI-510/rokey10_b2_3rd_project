import pytest
from fakes import FakeNode, wait_until
from repair_interfaces.msg import TaskState

from repair_control.move_backend import make_backend
from repair_control.scenario_fsm import ScenarioRunner


def test_make_backend_names():
    n = FakeNode()
    assert make_backend('reservations', n).name == 'reservations'
    with pytest.raises(ValueError):
        make_backend('nope', n)


def test_scenario_only_talks_to_mover():
    """이동 방식을 바꿔도 시나리오가 그대로 동작하는지 — 실패하는 백엔드로 바꾸면 작업이 FAILED."""
    n = FakeNode()
    n.mover = type("RejectMoves", (), {"go": lambda *args, **kwargs: False})()
    robots = n.allocator.pick(n.robots, 1)
    task = n.tasks.create(['part_A'], 'lift_1', robots)
    n.inventory.take('part_A')
    robots[0].task_id = task.id
    ScenarioRunner(n, task, robots).start()
    assert wait_until(lambda: task.state == TaskState.FAILED)
    assert n.inventory.items['part_A']['count'] == 5              # 못 집었으니 재고 복구
