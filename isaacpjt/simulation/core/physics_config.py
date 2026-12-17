"""Timing shared by live Isaac entry points."""

import math


def simulation_rates(cfg):
    """Resolve the live timing settings once, in Hz."""
    physics_hz = float(cfg['physics_hz'])
    rendering_hz = float(cfg['rendering_hz'])
    if not all(math.isfinite(hz) and hz > 0 for hz in (physics_hz, rendering_hz)):
        raise ValueError('Simulation rates must be finite and positive')
    ratio = physics_hz / rendering_hz
    if ratio < 1 or not math.isclose(ratio, round(ratio)):
        raise ValueError('Physics Hz must be an integer multiple of rendering Hz')
    return physics_hz, rendering_hz
STAGE_UNITS_M = 1.0
