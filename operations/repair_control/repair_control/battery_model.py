"""가짜 배터리. Isaac 에 배터리가 없어서 관제가 흉내 낸다.

이동 중: drain_moving 만큼 감소 · 그 외 작업 중: drain_working · 충전소 대기: charge_rate 만큼 증가
assign_min 밑으로 떨어지면 'low' 알림 1번 (다시 assign_min + 5 위로 충전되면 'ok' 1번 · 경계에서 반복 알림 방지).
"""
from repair_interfaces.msg import RobotState


class BatteryModel:
    def __init__(self, cfg: dict):
        self.drain_moving = float(cfg.get('drain_moving', 0.3))
        self.drain_working = float(cfg.get('drain_working', 0.05))
        self.charge_rate = float(cfg.get('charge_rate', 0.5))
        self.assign_min = float(cfg.get('assign_min', 40.0))
        self._low = {}                     # robot_id → 지금 기준 미달로 알렸는지

    def update(self, robots, dt: float) -> list:
        """배터리 갱신 → [(로봇, 'low' | 'ok')] 기준선을 넘나든 로봇 (알림용)."""
        changed = []
        for r in robots:
            if r.state == RobotState.MOVING:
                d = -self.drain_moving
            elif r.state == RobotState.CHARGING and r.location == r.home:
                d = self.charge_rate
            elif r.state == RobotState.ESTOP:
                d = 0.0
            else:
                d = -self.drain_working
            r.battery = min(100.0, max(0.0, r.battery + d * dt))
            low = self._low.get(r.id)
            if low is None:                                # 처음 보는 로봇: 시작값으로 기준만 잡고 알리지 않음
                self._low[r.id] = r.battery < self.assign_min
            elif not low and r.battery < self.assign_min:
                self._low[r.id] = True
                changed.append((r, 'low'))
            elif low and r.battery >= self.assign_min + 5.0:
                self._low[r.id] = False
                changed.append((r, 'ok'))
        return changed
