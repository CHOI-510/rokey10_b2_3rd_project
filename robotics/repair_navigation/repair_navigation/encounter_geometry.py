"""Geometry for evaluating a two-robot encounter on a shared metric grid.

Callers supply a fresh costmap and poses in the same frame. This module
selects a candidate only. It does not publish velocity or authorize motion.
"""

from dataclasses import dataclass
from math import ceil, cos, floor, hypot, sin
from typing import Optional, Sequence


@dataclass(frozen=True)
class Footprint:
    half_length: float
    half_width: float


@dataclass(frozen=True)
class RobotPose:
    robot_id: str
    x: float
    y: float
    yaw: float
    footprint: Footprint


@dataclass(frozen=True)
class Rectangle:
    x: float
    y: float
    yaw: float
    half_length: float
    half_width: float

    @property
    def axes(self):
        c, s = cos(self.yaw), sin(self.yaw)
        return (c, s), (-s, c)

    def extent(self, axis):
        (fx, fy), (sx, sy) = self.axes
        x, y = axis
        return self.half_length * abs(x * fx + y * fy) + self.half_width * abs(x * sx + y * sy)

    def intersects(self, other):
        dx, dy = other.x - self.x, other.y - self.y
        return all(
            abs(dx * ux + dy * uy) <= self.extent((ux, uy)) + other.extent((ux, uy))
            for ux, uy in (*self.axes, *other.axes)
        )


@dataclass(frozen=True)
class CostGrid:
    """Axis-aligned costmap in the poses' frame, normalized to 0–100.

    Unknown cells and cells outside the map cannot certify a maneuver.
    """

    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    cells: Sequence[int]

    def clear(self, rect):
        res = self.resolution
        hx, hy = rect.extent((1, 0)), rect.extent((0, 1))
        x0 = floor((rect.x - hx - self.origin_x) / res)
        x1 = floor((rect.x + hx - self.origin_x) / res)
        y0 = floor((rect.y - hy - self.origin_y) / res)
        y1 = floor((rect.y + hy - self.origin_y) / res)
        if x0 < 0 or y0 < 0 or x1 >= self.width or y1 >= self.height:
            return False
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                if self.cells[y * self.width + x] == 0:
                    continue
                cell = Rectangle(self.origin_x + (x + .5) * res,
                                 self.origin_y + (y + .5) * res, 0, res / 2, res / 2)
                if rect.intersects(cell):
                    return False
        return True


@dataclass(frozen=True)
class YieldManeuver:
    robot_id: str
    waiting_robot_id: str
    motion: str
    x: float
    y: float
    yaw: float
    clearance: float


def predicted_encounter(first, second, first_velocity, second_velocity, *, horizon, margin):
    """Screen for two moving robots whose projected footprints may overlap.

    Velocities are in the poses' shared frame. Circumscribed radii account for
    the body corners and keep this screen conservative as headings change.
    """
    if horizon <= 0 or margin < 0:
        raise ValueError('Expected a positive lookahead and nonnegative margin')
    if hypot(*first_velocity) == 0 or hypot(*second_velocity) == 0:
        return False
    dx, dy = second.x - first.x, second.y - first.y
    vx, vy = second_velocity[0] - first_velocity[0], second_velocity[1] - first_velocity[1]
    closing = -(dx * vx + dy * vy)
    if closing <= 0:
        return False
    when = min(horizon, closing / (vx * vx + vy * vy))
    limit = sum(
        hypot(p.footprint.half_length + margin, p.footprint.half_width + margin)
        for p in (first, second)
    )
    return hypot(dx + when * vx, dy + when * vy) <= limit


def _footprint(pose, margin):
    return Rectangle(pose.x, pose.y, pose.yaw,
                     pose.footprint.half_length + margin, pose.footprint.half_width + margin)


def _sweep(rect, forward, lateral):
    if forward and lateral:
        raise ValueError('Expected a straight movement along one chassis axis')
    (fx, fy), (sx, sy) = rect.axes
    x, y = rect.x + forward * fx + lateral * sx, rect.y + forward * fy + lateral * sy
    sweep = Rectangle((rect.x + x) / 2, (rect.y + y) / 2, rect.yaw,
                      rect.half_length + abs(forward) / 2, rect.half_width + abs(lateral) / 2)
    return sweep, Rectangle(x, y, rect.yaw, rect.half_length, rect.half_width)


def choose_lateral_yield(first, second, grid, *, margin, max_shift, priorities=None) -> Optional[YieldManeuver]:
    """Choose a straight lateral move that leaves a full corridor for the peer.

    The caller must establish an encounter and stop both robots before using
    the result. A candidate needs both a clear swept footprint and a clear
    passing corridor at the prospective stopped pose. When both robots can
    yield, the lower-priority robot (smaller value in priorities) yields first.
    """
    if first.robot_id == second.robot_id or margin < 0 or max_shift <= 0 or grid.resolution <= 0:
        raise ValueError('Expected distinct robots and valid clearance limits')
    candidates = []
    for mover, peer in ((first, second), (second, first)):
        moving = _footprint(mover, margin)
        waiting = _footprint(peer, margin)
        heading = waiting.axes[0]
        ahead = (mover.x - peer.x) * heading[0] + (mover.y - peer.y) * heading[1]
        if ahead <= 0:
            continue
        # The rear of the passing robot must clear the stopped robot's far edge.
        clear_distance = ahead + moving.extent(heading) + waiting.half_length + grid.resolution
        pass_sweep, _ = _sweep(waiting, clear_distance, 0)
        if not grid.clear(pass_sweep):
            continue
        steps = max(1, ceil(max_shift / grid.resolution))
        for sign, side in ((1, 'left'), (-1, 'right')):
            feasible = []
            for step in range(1, steps + 1):
                distance = step * max_shift / steps
                sweep, parked = _sweep(moving, 0, sign * distance)
                if waiting.intersects(sweep) or not grid.clear(sweep):
                    break
                if not parked.intersects(pass_sweep):
                    feasible.append((distance, parked))
            if feasible:
                min_d = feasible[0][0]
                pick_idx = next(
                    (i for i, (d, _) in enumerate(feasible) if d - min_d >= 0.14),
                    len(feasible) - 1,
                )
                closest, parked = feasible[pick_idx]
                usable = feasible[-1][0]
                candidates.append((usable, closest, YieldManeuver(
                    mover.robot_id, peer.robot_id, side, parked.x, parked.y, parked.yaw, usable)))
    if not candidates:
        return None
    pri = priorities or {}
    return min(candidates, key=lambda item: (
        pri.get(item[2].robot_id, 0), -item[0], item[2].robot_id, item[1], item[2].motion
    ))[2]


def safe_retreat(robot, peer, grid, *, margin, distance) -> Optional[YieldManeuver]:
    """Check a bounded straight retreat after both lateral options fail."""
    if distance <= 0 or margin < 0:
        raise ValueError('Expected positive retreat distance and nonnegative margin')
    moving = _footprint(robot, margin)
    waiting = _footprint(peer, margin)
    sweep, end = _sweep(moving, -distance, 0)
    if waiting.intersects(sweep) or not grid.clear(sweep):
        return None
    if hypot(end.x - peer.x, end.y - peer.y) <= hypot(robot.x - peer.x, robot.y - peer.y):
        return None
    return YieldManeuver(robot.robot_id, peer.robot_id, 'retreat', end.x, end.y, end.yaw, distance)
