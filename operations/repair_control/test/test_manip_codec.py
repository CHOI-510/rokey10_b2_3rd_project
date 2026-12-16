import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'robotics/repair_manipulator'))
from repair_manipulator.manip_codec import arm_command, forced_code, parse_result  # noqa: E402


def test_arm_command_and_results():
    assert arm_command('ab-1', 'table_scan', '', 'lift_1_tray') == 'ab-1 table_scan - lift_1_tray'
    assert parse_result('ok a,b') == (True, 'OK', ['a', 'b'], '')
    assert parse_result('fail TABLE_FULL 트레이 가득') == (False, 'TABLE_FULL', [], '트레이 가득')
    assert parse_result('fail weird')[1] == 'FAILED'
    assert forced_code('table_place=TABLE_FULL,pour=FAILED', 'pour') == 'FAILED' and forced_code('', 'pour') is None
