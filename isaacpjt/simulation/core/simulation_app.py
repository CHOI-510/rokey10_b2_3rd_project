"""Load Isaac only in its own Python process."""


def create_simulation_app(*, headless, extra_args, **options):
    from isaacsim import SimulationApp

    return SimulationApp(dict(headless=headless, extra_args=extra_args, **options))
