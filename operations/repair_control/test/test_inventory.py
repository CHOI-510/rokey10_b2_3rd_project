from repair_control.inventory import Inventory


def make():
    return Inventory({'inventory': {'part_A': {'location': 'stock', 'count': 2, 'min': 1}}})


def test_lacking():
    inv = make()
    assert inv.lacking(['part_A', 'part_A']) is None
    assert inv.lacking(['part_A'] * 3) == 'part_A'
    assert inv.lacking(['waste']) is None                         # 관리 대상 아님 → 무시


def test_adjust_never_below_zero():
    inv = make()
    assert inv.adjust('part_A', -2) == 0
    assert inv.adjust('part_A', -1) is None
    assert inv.adjust('nothing', 1) is None
    assert inv.adjust('part_A', 5) == 5
