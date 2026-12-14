"""Translate the standalone Isaac demo's report into action diagnostics."""
from repair_interfaces.action import CooperativeTransport


def diagnostic_result(report, *, run_id, exit_code):
    """The current CLI report provides no control handoff or stop evidence."""
    if not run_id or not isinstance(report, dict) or report.get('run_id') != run_id:
        message = 'Isaac 실행 결과 누락 또는 실행 ID 불일치'
    elif exit_code == 0 and report.get('verdict') == 'PASS':
        message = 'Isaac CLI PASS · 양쪽 정지 및 제어권 인계 미확인'
    else:
        reason = report.get('reason') or '결과 판정 불가'
        message = f'Isaac CLI 실패 (exit={exit_code}) · {reason}'
    return CooperativeTransport.Result(message=message)
