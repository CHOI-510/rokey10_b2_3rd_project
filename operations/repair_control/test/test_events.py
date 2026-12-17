"""EventLog — rclpy 로거 규칙(호출하는 줄마다 심각도 고정)을 지키는지.
12/11 fake 실행에서 '작업 거절' warn 한 번에 control_node 가 죽었던 버그의 회귀 테스트.
"""
import inspect

from repair_control.events import EventLog


class StrictLogger:
    """rclpy RcutilsLogger 처럼: 같은 줄에서 다른 심각도로 부르면 ValueError."""

    def __init__(self):
        self.severity_at = {}

    def _log(self, sev, msg):
        caller = inspect.stack()[2]
        key = (caller.filename, caller.lineno)
        if self.severity_at.setdefault(key, sev) != sev:
            raise ValueError('Logger severity cannot be changed between calls.')

    def info(self, msg):
        self._log('info', msg)

    def warning(self, msg):
        self._log('warn', msg)

    def error(self, msg):
        self._log('error', msg)


def test_mixed_levels_do_not_crash():
    log = EventLog(StrictLogger())
    log.info('a')
    log.warn('b')                    # 예전 코드는 여기서 ValueError
    log.error('c')
    log.info('d')
    assert [e['level'] for e in log.recent] == ['info', 'warn', 'error', 'info']
