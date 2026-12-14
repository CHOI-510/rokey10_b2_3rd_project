"""Inject late acceptance and rejected cancellation into the existing L2 executor."""

from concurrent.futures import Future
from types import SimpleNamespace

from repair_navigation import l2_execution as execution


def test_late_accepted_goal_is_canceled_without_releasing_quarantine(monkeypatch):
    mover = execution.L2Execution.__new__(execution.L2Execution)
    mover.gate = None
    mover.alignment = SimpleNamespace(stop=lambda: None)
    pending = Future()
    requests = []
    monkeypatch.setattr(execution.rclpy, 'ok', lambda: True)
    ticks = iter([0., 4.])
    monkeypatch.setattr(execution.time, 'monotonic', lambda: next(ticks, 4.))
    assert not mover.terminal_and_stopped(pending, None)
    pending.set_result(SimpleNamespace(accepted=True, cancel_goal_async=lambda: requests.append('cancel')))
    assert requests == ['cancel']


def test_cancel_ack_does_not_replace_action_terminal(monkeypatch):
    mover = execution.L2Execution.__new__(execution.L2Execution)
    mover.gate = None
    mover.alignment = SimpleNamespace(stop=lambda: None)
    mover.confirm_stopped = lambda: True
    pending, result = Future(), Future()
    cancel = []
    pending.set_result(SimpleNamespace(accepted=True, cancel_goal_async=lambda: cancel.append('cancel')))
    monkeypatch.setattr(execution.rclpy, 'ok', lambda: True)
    ticks = iter([0., 4.])
    monkeypatch.setattr(execution.time, 'monotonic', lambda: next(ticks, 4.))
    assert not mover.terminal_and_stopped(pending, result)
    assert cancel == ['cancel']
