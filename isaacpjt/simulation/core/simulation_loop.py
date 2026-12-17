"""Advance a single World per runtime iteration."""


def simulation_steps(app, world, *, no_render):
    step = 0
    while app.is_running():
        step += 1
        world.step(render=not no_render or step % 8 == 0)
        yield step
