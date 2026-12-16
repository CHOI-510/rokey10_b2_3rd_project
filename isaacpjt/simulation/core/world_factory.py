"""Isaac World construction, after the caller opens and composes the stage."""

from .physics_config import PHYSICS_DT, STAGE_UNITS_M


def create_world(rendering_hz):
    from isaacsim.core.api import World

    return World(physics_dt=PHYSICS_DT, rendering_dt=1.0 / rendering_hz,
                 stage_units_in_meters=STAGE_UNITS_M)
