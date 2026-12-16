"""Backend registration and the default reservation implementation."""
from .reservations import go as reservation_go


class ReservationBackend:
    name = 'reservations'

    def __init__(self, node):
        self.node = node

    def go(self, robot, loc, check=lambda: None) -> bool:
        return reservation_go(self.node, robot, loc, check)


BACKENDS = {b.name: b for b in (ReservationBackend,)}


def make_backend(name: str, node, extensions=None):
    backends = {**BACKENDS, **(extensions or {})}
    if name not in backends:
        raise ValueError(f'move_backend 는 {list(backends)} 중 하나: {name}')
    return backends[name](node)
