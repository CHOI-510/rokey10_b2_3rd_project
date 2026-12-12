"""CPU-only range-noise helper shared by the PhysX scan publisher and tests."""
import math
import random


def add_distance_noise(ranges, sigma, range_min, range_max, rng=None):
    """Apply zero-mean Gaussian distance noise to valid finite returns.

    Invalid/non-finite returns are preserved. A perturbed return outside the
    sensor's declared range becomes +inf, matching LaserScan invalid semantics.
    """
    sigma = float(sigma)
    range_min, range_max = float(range_min), float(range_max)
    if not math.isfinite(sigma) or sigma < 0:
        raise ValueError('noise sigma must be finite and non-negative')
    if not (math.isfinite(range_min) and math.isfinite(range_max) and 0 <= range_min < range_max):
        raise ValueError('range limits must be finite and satisfy 0 <= min < max')
    values = list(ranges)
    if sigma == 0:
        return values
    rng = rng or random
    output = []
    for raw in values:
        distance = float(raw)
        if not math.isfinite(distance) or not range_min <= distance <= range_max:
            output.append(raw)
            continue
        measured = distance + rng.gauss(0.0, sigma)
        output.append(measured if range_min <= measured <= range_max else math.inf)
    return output
