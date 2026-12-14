"""이동 방식 갈아끼우기. 관제 시나리오는 node.mover.go(robot, 장소) 만 부른다.

  ros2 run repair_control control_node --ros-args -p move_backend:=reservations   (기본)
  ros2 run repair_control control_node --ros-args -p move_backend:=rmf

- reservations : 관제가 목적지를 예약하고 /robotN/move_to 를 직접 호출 (reservations.py)
- rmf          : 같은 목적지 예약(인터락)을 잡은 뒤 주행만 Open-RMF 태스크로 맡긴다 (rmf_backend.py).
                 RMF 가 교통 정리를 하고, fleet adapter(repair_rmf 레포)가 /robotN/move_to 를 부른다.
둘 다 성공하면 True, 실패 · 취소면 False 를 돌려주는 같은 모양이라 시나리오 코드는 그대로다.
"""
from .reservations import go as reservation_go
from .rmf_backend import RmfBackend


class ReservationBackend:
    name = 'reservations'

    def __init__(self, node):
        self.node = node

    def go(self, robot, loc, check=lambda: None) -> bool:
        return reservation_go(self.node, robot, loc, check)


BACKENDS = {b.name: b for b in (ReservationBackend, RmfBackend)}


def make_backend(name: str, node):
    if name not in BACKENDS:
        raise ValueError(f'move_backend 는 {list(BACKENDS)} 중 하나: {name}')
    return BACKENDS[name](node)
