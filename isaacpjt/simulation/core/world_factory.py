"""Isaac World construction, after the caller opens and composes the stage."""

from .physics_config import STAGE_UNITS_M


def create_world(rendering_hz, *, physics_hz):
    from isaacsim.core.api import World

    return World(physics_dt=1.0 / physics_hz, rendering_dt=1.0 / rendering_hz,
                 stage_units_in_meters=STAGE_UNITS_M)
