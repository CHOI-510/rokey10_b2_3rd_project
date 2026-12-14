import pytest

from repair_control.isaac_cooperative_report import diagnostic_result


@pytest.mark.parametrize(('report_id', 'verdict', 'exit_code', 'message'), [
    ('attempt-1', 'PASS', 0, 'CLI PASS'),
    ('attempt-1', 'FAIL', 1, 'CLI 실패'),
    ('attempt-1', 'PASS', 1, 'CLI 실패'),
    ('previous', 'PASS', 0, 'ID 불일치'),
    (None, 'PASS', 0, 'ID 불일치'),
])
def test_demo_report_supplies_diagnostics_only(report_id, verdict, exit_code, message):
    result = diagnostic_result({
        'run_id': report_id,
        'verdict': verdict,
        'place_metrics': {'placed_ok': True},
        'wheel_zero_targets_sent': {'robot1_leader': True, 'robot2_follower': True},
    }, run_id='attempt-1', exit_code=exit_code)
    assert message in result.message
    assert not any((result.success, result.leader_stopped, result.follower_stopped,
                    result.returned_home, result.stock_at_pickup))
