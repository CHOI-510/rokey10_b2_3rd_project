"""Match an approved RMF trajectory slice and enforce its space/time envelope."""

import math


class PathInvalid(RuntimeError):
    pass


def command_points(command):
    if command['map'] != 'L1':
        raise PathInvalid('Itinerary is outside the supported map')
    points = [(point['ros_ns'], *point['pose']) for point in command['waypoints']]
    if not points or any(len(p) != 4 or type(p[0]) is not int or p[0] <= 0
                         or not all(map(math.isfinite, p[1:])) for p in points):
        raise PathInvalid('Invalid trajectory sample')
    for a, b in zip(points, points[1:]):
        if a[0] >= b[0]:
            raise PathInvalid('Trajectory times must increase')
    return points


def distance_to_segment(pose, start, end):
    dx, dy = end[1] - start[1], end[2] - start[2]
    length2 = dx * dx + dy * dy
    if length2 <= 1e-12:
        return math.dist(pose[:2], start[1:3]), 0.0
    fraction = ((pose[0] - start[1]) * dx + (pose[1] - start[2]) * dy) / length2
    clamped = max(0.0, min(1.0, fraction))
    return math.hypot(pose[0] - start[1] - clamped * dx,
                      pose[1] - start[2] - clamped * dy), fraction


def require_envelope(pose, start, end, clock, tolerance=0.10):
    distance, fraction = distance_to_segment(pose, start, end)
    length = math.dist(start[1:3], end[1:3])
    duration = end[0] - start[0]
    allowed = max(0.0, min(1.0, (clock - start[0]) / duration)) if duration else 0.0
    if distance > tolerance or (fraction - allowed) * length > tolerance:
        raise PathInvalid('Pose left the approved time/space envelope')
