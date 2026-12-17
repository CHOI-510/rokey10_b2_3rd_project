"""신규 품목 7종이 관제 흐름(검증 재료 · 배정 · 운반 · 회수 · 재고)에 config 로만 연결되는지 (ROS 없이).

품목별 차이는 locations.yaml items(requires · pick_from · return_to)와 inventory.yaml 에서만 온다.
초기 재고는 0이라 시험할 때만 메모리에서 1개를 넣는다 (yaml · DB 수량은 그대로).
"""
import pytest
from fakes import FakeNode, wait_until

from repair_common.config_loader import load_inventory, load_locations
from repair_control.scenario_fsm import ScenarioRunner
from repair_control.scenarios import retail_supply
from repair_database.db import RepairDB
from repair_interfaces.msg import TaskState

NEW_ITEMS = ('toolbox_A', 'toolbox_B', 'bulb_box', 'engine_oil', 'washer_fluid', 'stock_box_s', 'stock_box_l')
ITEMS = load_locations()['items']


def _start(node, items):
    robots = node.allocator.pick(node.robots, len(items), requirements=[ITEMS[i].get('requires') for i in items])
    assert robots is not None
    task = node.tasks.create(items, 'lift_1', robots)
    node.inventory.take_all(items)
    for r in robots:
        r.task_id = task.id
    ScenarioRunner(node, task, robots).start()
    return task, robots


def test_new_items_registered_with_zero_stock():
    inv = load_inventory()['inventory']
    for item in NEW_ITEMS:
        assert item in ITEMS and inv[item]['count'] == 0
    assert FakeNode().inventory.lacking(['toolbox_A']) == 'toolbox_A'          # 재고 0 → 접수 거절 사유


@pytest.mark.parametrize('item', NEW_ITEMS)
def test_new_item_full_cycle(item):
    stock = ITEMS[item].get('supply_skill') == 'stock_pick'
    node = FakeNode(profile='fake_slots' if stock else 'real', db=RepairDB(':memory:') if stock else None)
    node.inventory.items[item]['count'] = 1
    spec = ITEMS[item]
    task, (robot,) = _start(node, [item])
    assert robot.hardware == spec['requires']                                  # 흡착 = stock_box_s/l 만
    assert wait_until(lambda: task.state in (TaskState.ASSISTING, TaskState.SUCCESS))
    task.done_event.set()
    assert wait_until(lambda: task.state == TaskState.SUCCESS)
    assert ('move', spec['pick_from']) in robot.log and ('pick', item) in robot.log
    if item in retail_supply.BOTTLES:                                          # 판매품: 윗면 관측 → 전용 적치
        assert node.detector.retail_top_calls == [item]
        assert ('place', item, 'retail_place:lift_1') in robot.log
    else:
        assert ('place', item, spec['place_preset']) in robot.log
    returned = [e for e in robot.log if e[0] == 'place' and e[2] == spec.get('return_preset')]
    if spec.get('return_to'):                                                  # 공구상자: 회수 → 반납 → 재고 +1
        assert returned and ('move', spec['return_to']) in robot.log
        assert node.inventory.items[item]['count'] == 1
    else:                                                                      # 소모품: 회수 없음 · 출고 유지
        assert not node.tasks.return_item_of(item)
        assert node.inventory.items[item]['count'] == 0


def test_allocator_matches_mixed_hardware_independently_of_request_policy():
    node = FakeNode()
    for item in ('toolbox_A', 'stock_box_l'):
        node.inventory.items[item]['count'] = 1
    robots = node.allocator.pick(node.robots, 2, requirements=['gripper', 'suction'])
    assert [r.hardware for r in robots] == ['gripper', 'suction']


@pytest.mark.parametrize('item', retail_supply.BOTTLES)
def test_retail_place_failure_keeps_stock_out(item):
    node = FakeNode()
    node.inventory.items[item]['count'] = 1
    for r in node.robots.values():
        r.place = lambda *_: False                                             # 집은 뒤 적치 실패
    task, (robot,) = _start(node, [item])
    assert wait_until(lambda: task.finished())
    assert task.state == TaskState.FAILED and robot.holding == item
    assert robot.control_override == 'QUARANTINED'
    assert node.inventory.items[item]['count'] == 0


def test_pick_failure_returns_new_item_stock():
    node = FakeNode(detect_fail=('stock_box_l',), profile='fake_slots', db=RepairDB(':memory:'))                               # 비전 매핑 전 실제 인식 실패와 같은 경로
    node.inventory.items['stock_box_l']['count'] = 1
    task, _ = _start(node, ['stock_box_l'])
    assert wait_until(lambda: task.finished())
    assert task.state == TaskState.FAILED
    assert node.inventory.items['stock_box_l']['count'] == 1                    # 집기 전 실패 → 출고 되돌림


@pytest.mark.parametrize('item', retail_supply.BOTTLES)
def test_retail_observation_failure_quarantines_and_holds_stock(item):
    node = FakeNode(detect_fail=(item,))                                       # 관측 자세 후 인식 실패 = 팔 상태 미확인
    node.inventory.items[item]['count'] = 1
    task, (robot,) = _start(node, [item])
    assert wait_until(lambda: task.finished())
    assert task.state == TaskState.FAILED and ('pick', item) not in robot.log
    assert robot.control_override == 'QUARANTINED'
    assert node.inventory.items[item]['count'] == 0
