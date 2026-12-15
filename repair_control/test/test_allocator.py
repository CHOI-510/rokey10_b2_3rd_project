from fakes import FakeNode
from repair_interfaces.msg import RobotState


def test_auto_picks_highest_battery_and_skips_low():
    n = FakeNode()
    chosen = n.allocator.pick(n.robots, 2)
    assert [r.id for r in chosen] == ['robot1', 'robot2']          # 95%, 85%


def test_low_battery_robot_never_auto_assigned():
    n = FakeNode()
    chosen = n.allocator.pick(n.robots, 3)
    assert 'robot4' not in [r.id for r in chosen]                  # 35% < 40%


def test_requested_robot_plus_auto():
    n = FakeNode()
    chosen = n.allocator.pick(n.robots, 2, ['robot3', ''])
    assert [r.id for r in chosen] == ['robot3', 'robot1']


def test_requested_robot_ignores_battery_rule():
    n = FakeNode()
    chosen = n.allocator.pick(n.robots, 1, ['robot4'])
    assert chosen[0].id == 'robot4'


def test_busy_robot_not_assignable():
    n = FakeNode()
    n.robots['robot1'].task_id = 'T001'
    assert n.allocator.pick(n.robots, 1, ['robot1']) is None
    assert n.allocator.pick(n.robots, 1)[0].id == 'robot2'


def test_not_enough_robots_returns_none():
    n = FakeNode()
    for r in n.robots.values():
        r.state = RobotState.FAILED
    assert n.allocator.pick(n.robots, 1) is None


def test_auto_reserves_gripper_for_required_item():
    n = FakeNode()
    chosen = n.allocator.pick(n.robots, 3, requirements=[None, 'gripper', 'gripper'])
    assert [r.id for r in chosen] == ['robot3', 'robot1', 'robot2']


def test_requested_robot_with_wrong_hardware_is_rejected():
    n = FakeNode()
    assert n.allocator.pick(n.robots, 1, ['robot3'], ['gripper']) is None


def test_no_candidate_with_required_hardware():
    n = FakeNode()
    active = {'robot1': n.robots['robot1']}
    assert n.allocator.pick(active, 1, requirements=['suction']) is None


def test_explicit_empty_requirements_keep_battery_order():
    n = FakeNode()
    del n.robots['robot1'].hardware
    chosen = n.allocator.pick(n.robots, 2, requirements=[None, ''])
    assert [r.id for r in chosen] == ['robot1', 'robot2']


def test_config_item_requirements_match_demo_split():
    """투핑거 = 공구 · 공구상자 · 전구박스 · 범퍼 · 그 외, 흡착 = 재고 박스 대 · 소만."""
    from repair_common.config_loader import load_locations
    items = load_locations()['items']
    suction = {k for k, v in items.items() if v.get('requires') == 'suction'}
    assert suction == {'stock_box_s', 'stock_box_l'}
    assert all(v.get('requires') in ('gripper', 'suction') for v in items.values())
