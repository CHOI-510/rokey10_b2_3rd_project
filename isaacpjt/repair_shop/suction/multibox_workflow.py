"""Verified multi-box workflow controller; requires a real validated backend."""
from __future__ import annotations

from collections import Counter
from typing import Protocol
if __package__:
    from .multi_box_plan import plan_batches, plan_compaction
else:
    from multi_box_plan import plan_batches, plan_compaction


class WorkflowError(RuntimeError):
    pass


class Backend(Protocol):
    def scan_tray(self) -> dict:
        """Return {'complete': bool, 'boxes': [{id, kind, x_m, y_m}]}."""
        ...
    def move_in_tray(self, observation: dict, target: dict) -> None: ...
    def collect_and_place(self, kind: str, placement) -> None: ...
    def deliver_tray(self, expected_kinds: list[str]) -> None: ...
    def return_to_shelf(self) -> None: ...


def _scan(backend, expected):
    snapshot = backend.scan_tray()
    if not snapshot.get('complete'):
        raise WorkflowError('트레이 시야 또는 탐지 완전성 미확인')
    observed = snapshot.get('boxes')
    if not isinstance(observed, list):
        raise WorkflowError('트레이 감지 결과 없음')
    if Counter(b['kind'] for b in observed) != Counter(expected):
        raise WorkflowError('트레이 감지 수량 불일치')
    return observed


def gap_moves(plan, observed, gap_tol_m):
    """Keep only moves that close a gap on the -Y (packed) side. A box already at or past its
    target on -Y is touching the wall / neighbor; moving it toward +Y (the empty side) is wrong."""
    by_id = {b['id']: b for b in observed}
    return [m for m in plan['moves'] if float(by_id[m['id']]['y_m']) - m['target_y_m'] > gap_tol_m]


def compact_for_incoming(backend, expected: list[str], incoming_id: str, kind: str):
    """Scan tray; if any box has a gap toward -Y, push every such box toward -Y (-Y side first).

    Each box is moved at most once per call (scan noise of a few mm must not make the robot
    chase the same box). The move pushes toward -Y until contact, never toward the empty +Y side.
    """
    loose_gap = max(getattr(backend, 'compaction_tolerance_m', 0.002), 0.002)
    tight_gap = 0.003
    committed = False
    moved: set[str] = set()
    for _ in range(8):
        observed = _scan(backend, expected)
        plan = plan_compaction(observed, (incoming_id, kind), position_tolerance_m=0.0)
        moves = gap_moves(plan, observed, tight_gap if committed else loose_gap)
        if moves and not committed:
            committed = True
            moves = gap_moves(plan, observed, tight_gap)
        pending = [m for m in moves if m['id'] not in moved]
        if not pending:
            return plan['incoming']
        move = next((m for m in pending if not m['swept_box_blockers']), None)
        if move is None:
            raise WorkflowError('트레이 박스 이동 경로가 막힘')
        source = next(b for b in observed if b['id'] == move['id'])
        backend.move_in_tray(source, move)
        moved.add(move['id'])
    raise WorkflowError('트레이 정리 재시도 한도 초과')


def run_order(large: int, small: int, backend: Backend):
    """Execute only with a real, validated backend; rescan after every move."""
    batches = plan_batches(large, small)
    completed = []
    compacts_after_dock = getattr(backend, 'compacts_after_dock', False)
    for trip_index, batch in enumerate(batches):
        if trip_index:
            backend.return_to_shelf()
        expected = []
        _scan(backend, expected)
        for item_index, kind in enumerate(batch):
            incoming_id = f'incoming-{trip_index}-{item_index}'
            if compacts_after_dock:
                # When tray has boxes, backend scans & compacts after approaching the new box (dock).
                placement = plan_compaction([], ('empty-slot', kind))['incoming'] if not expected else None
                backend.collect_and_place(kind, placement, expected_kinds=list(expected), incoming_id=incoming_id)
            else:
                placement = compact_for_incoming(backend, expected, incoming_id, kind)
                backend.collect_and_place(kind, placement)
            expected.append(kind)
            if not compacts_after_dock or item_index == len(batch) - 1:
                _scan(backend, expected)
        backend.deliver_tray(list(batch))
        _scan(backend, [])
        completed.append(list(batch))
    return completed
