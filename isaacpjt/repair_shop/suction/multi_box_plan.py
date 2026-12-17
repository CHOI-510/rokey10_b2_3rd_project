"""Conservative one-layer batch and tray-layout planning for suction boxes.

Coordinates are in the pedestal frame. This module plans only: every observed
box must be verified by perception and every move executed/checked by a robot.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from shop_config import size_m  # noqa: E402

TRAY_X = (-.580, -.300)
TRAY_Y = (-.360, .360)
# footprint x, y, height after rotation to fit the tray (L is turned 90 deg) · sizes from repair_common/config/assets.yaml
_L, _S = size_m('stock_box_l'), size_m('stock_box_s')
BOX = {'L': (_L[1], _L[0], _L[2]), 'S': _S}
CAPACITY = (('L', 'L'), ('L', 'S', 'S'), ('S', 'S', 'S'))
WALL_CLEARANCE = .003
CLEARANCE = .007


@dataclass(frozen=True)
class Placement:
    box_id: str
    kind: str
    center_x_m: float
    center_y_m: float
    x_size_m: float
    y_size_m: float


def plan_batches(large: int, small: int) -> list[list[str]]:
    """Minimize trips, accounting for L2 / L1+S2 / S3 capacities."""
    if type(large) is not int or type(small) is not int or large < 0 or small < 0:
        raise ValueError('box counts must be non-negative integers')
    if large + small > 300:
        raise ValueError('too many boxes for this experimental planner')
    @lru_cache(None)
    def solve(l, s):
        if not l and not s:
            return ()
        best = None
        for template in CAPACITY:
            nl = min(l, template.count('L'))
            ns = min(s, template.count('S'))
            if nl + ns == 0:
                continue
            batch = ('L',)*nl + ('S',)*ns
            candidate = (batch,) + solve(l-nl, s-ns)
            if best is None or len(candidate) < len(best):
                best = candidate
        return best
    return [list(batch) for batch in solve(large, small)]


def compact_layout(items: list[tuple[str, str]]) -> list[Placement]:
    """Arrange identified boxes toward negative tray Y with 3 mm gaps.

    The caller must validate the observed poses and collision-free moves.
    """
    if len({i for i, _ in items}) != len(items):
        raise ValueError('duplicate box identity')
    if any(k not in BOX for _, k in items):
        raise ValueError('unknown box size')
    ordered = sorted(items, key=lambda i: (i[1] != 'L', i[0]))
    kinds = [k for _, k in ordered]
    if not any(kinds.count('L') <= t.count('L') and kinds.count('S') <= t.count('S') for t in CAPACITY):
        raise ValueError('contents exceed supported one-trip configurations')
    cursor = TRAY_Y[0] + WALL_CLEARANCE
    result = []
    for box_id, kind in ordered:
        xsize, ysize, _ = BOX[kind]
        center_y = cursor + ysize / 2
        if center_y + ysize / 2 + WALL_CLEARANCE > TRAY_Y[1] + 1e-9:
            raise ValueError('insufficient tray clearance')
        result.append(Placement(box_id, kind, sum(TRAY_X)/2, center_y, xsize, ysize))
        cursor += ysize + CLEARANCE
    return result


def plan_compaction(observed: list[dict], next_box: tuple[str, str], position_tolerance_m=.002):
    """Return proposed box moves then insertion target from an explicit tray scan.

    Each observed record requires id, kind, and a measured tray-frame center.
    Executing a move requires a fresh scan after every move; this function does
    not move objects or treat its predictions as perception.
    """
    if next_box[0] in {b.get('id') for b in observed}:
        raise ValueError('incoming box already detected in tray')
    observed_sorted = sorted(observed, key=lambda b: (b['kind'] != 'L', float(b['y_m']), b['id']))
    key_map = {b['id']: (0, idx, b['id']) for idx, b in enumerate(observed_sorted)}
    key_map[next_box[0]] = (1, 0, next_box[0])
    all_items = [(b['id'], b['kind']) for b in observed_sorted] + [next_box]
    # Use compact_layout for capacity/clearance checks, then assign slots preserving observed order before incoming.
    ordered = sorted(all_items, key=lambda i: (i[1] != 'L', key_map[i[0]]))
    kinds = [k for _, k in ordered]
    if not any(kinds.count('L') <= t.count('L') and kinds.count('S') <= t.count('S') for t in CAPACITY):
        raise ValueError('contents exceed supported one-trip configurations')
    cursor = TRAY_Y[0] + WALL_CLEARANCE
    target = []
    for box_id, kind in ordered:
        xsize, ysize, _ = BOX[kind]
        center_y = cursor + ysize / 2
        if center_y + ysize / 2 + WALL_CLEARANCE > TRAY_Y[1] + 1e-9:
            raise ValueError('insufficient tray clearance')
        target.append(Placement(box_id, kind, sum(TRAY_X)/2, center_y, xsize, ysize))
        cursor += ysize + CLEARANCE
    by_id = {b['id']: b for b in observed}
    moves = []
    for p in target:
        if p.box_id not in by_id:
            continue
        b = by_id[p.box_id]
        x, y = float(b['x_m']), float(b['y_m'])
        if not (TRAY_X[0] <= x <= TRAY_X[1] and TRAY_Y[0] <= y <= TRAY_Y[1]):
            raise ValueError('detected box center outside tray')
        if ((x-p.center_x_m)**2 + (y-p.center_y_m)**2)**.5 > position_tolerance_m:
            moves.append({'id': p.box_id, 'target_x_m': p.center_x_m, 'target_y_m': p.center_y_m})
    incoming = next(p for p in target if p.box_id == next_box[0])
    # A straight reposition may sweep through a neighboring box. Never present
    # such a move as executable without a separate collision-free path plan.
    for move in moves:
        source = by_id[move['id']]
        sx, sy, _ = BOX[source['kind']]
        x0, y0 = float(source['x_m']), float(source['y_m'])
        x1, y1 = move['target_x_m'], move['target_y_m']
        sweep = (min(x0,x1)-sx/2, max(x0,x1)+sx/2,
                 min(y0,y1)-sy/2, max(y0,y1)+sy/2)
        blockers = []
        for other in observed:
            if other['id'] == move['id']:
                continue
            ox, oy = float(other['x_m']), float(other['y_m'])
            wx, wy, _ = BOX[other['kind']]
            if sweep[0] < ox+wx/2 and sweep[1] > ox-wx/2 and sweep[2] < oy+wy/2 and sweep[3] > oy-wy/2:
                blockers.append(other['id'])
        move['swept_box_blockers'] = blockers
    return {'moves': moves, 'incoming': incoming, 'ready_to_insert': not moves,
            'rescan_required_after_each_move': True,
            'requires_visibility_and_collision_validation': True}


WORKER_TRAY_BOUNDS = (0.9, 2.1, 5.2, 6.0)
WORKER_TRAY_COLUMNS = (1.68, 1.96, 1.38)
WORKER_TRAY_GAP = 0.025


def plan_worker_tray_slots(batches: list[list[str]],
                           bounds: tuple[float, float, float, float] = WORKER_TRAY_BOUNDS,
                           columns=WORKER_TRAY_COLUMNS, footprints=None) -> list[list[Placement]]:
    """Assign non-overlapping world-frame XY slots on Tray1 (far column first)."""
    footprints = BOX if footprints is None else footprints
    if len(batches) > len(columns):
        raise ValueError('order exceeds Tray1 non-overlapping column capacity')
    x_min, x_max, y_min, y_max = bounds
    result = []
    for trip_idx, batch in enumerate(batches):
        col_x = columns[trip_idx]
        cursor_y = y_min + WORKER_TRAY_GAP
        trip_slots = []
        for idx, kind in enumerate(batch):
            if kind not in BOX:
                raise ValueError('unknown box size')
            xsize, ysize = footprints[kind][:2]
            if col_x - xsize / 2 < x_min or col_x + xsize / 2 > x_max:
                raise ValueError('slot outside Tray1 X bounds')
            cy = cursor_y + ysize / 2
            if cy + ysize / 2 + WORKER_TRAY_GAP > y_max + 1e-9:
                raise ValueError('slot outside Tray1 Y bounds')
            trip_slots.append(Placement(f'trip{trip_idx}-{idx}', kind, col_x, cy, xsize, ysize))
            cursor_y += ysize + WORKER_TRAY_GAP
        result.append(trip_slots)
    return result
