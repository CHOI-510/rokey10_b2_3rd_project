"""이동 방식 갈아끼우기. 관제 시나리오는 node.mover.go(robot, 장소) 만 부른다.

  ros2 run repair_control control_node --ros-args -p move_backend:=fsm   (기본 · reservations 는 같은 것의 별칭)
  ros2 run repair_control control_node --ros-args -p move_backend:=rmf

- fsm : 관제가 목적지를 예약하고 /robotN/move_to 를 직접 호출 (reservations.py)
- rmf : 같은 예약(인터락)을 잡은 뒤 주행만 Open-RMF 태스크로 맡긴다 (rmf_backend.py)
둘 다 성공하면 True, 실패 · 취소면 False 를 돌려주는 같은 모양이라 시나리오 코드는 그대로다.
"""
from .reservations import go as reservation_go
from .rmf_backend import RmfBackend


class ReservationBackend:
    name = 'fsm'

    def __init__(self, node):
        self.node = node

    def go(self, robot, loc, check=lambda: None) -> bool:
        if not getattr(robot, 'arm_safe', True):
            return False
        return reservation_go(self.node, robot, loc, check)


BACKENDS = {'fsm': ReservationBackend, 'reservations': ReservationBackend, 'rmf': RmfBackend}   # reservations = fsm 별칭


def make_backend(name: str, node):
    if name not in BACKENDS:
        raise ValueError(f'move_backend 는 {list(BACKENDS)} 중 하나: {name}')
    backend = BACKENDS[name](node)
    backend.name = name
    return backend
