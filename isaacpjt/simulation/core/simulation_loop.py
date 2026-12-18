"""Advance a single World per runtime iteration."""


def simulation_steps(app, world, *, no_render, render_every=1):
    """Yield once per physics step, rendering every ``render_every``-th step.

    Skipped frames still advance physics and the caller's control code. Rendering, the
    viewport, camera frames and the scene's ROS graphs only advance on rendered frames.
    """
    step = 0
    period = 8 if no_render else max(1, int(render_every))
    while app.is_running():
        step += 1
        world.step(render=step % period == 0)
        yield step
