"""실행부 준비 여부 (capabilities.yaml). 꺼진 기능은 배정 · 이동 · 재고 차감 전에 UNSUPPORTED 로 거절한다."""


def supports_toolbox_cleanup(node):
    return (getattr(node, 'toolbox_staged', False)
            and getattr(node.mover, 'name', '') == 'reservations')


class Capabilities:
    def __init__(self, cfg: dict, profile: str = 'real'):
        c = dict(cfg.get('capabilities') or {})
        self.manip_task = bool(c.get('manip_task'))
        self.legacy_skills = set(c.get('legacy_skills') or [])
        self.skills = dict(c.get('skills') or {})
        self.features = dict(c.get('features') or {})
        self.stock_pick_items = set(c.get('stock_pick_items') or [])
        self.sensors = dict(c.get('sensors') or {})
        self.live_sensors = set()                 # 토픽 수신이 확인된 센서 (관제가 갱신)
        over = (cfg.get('profiles') or {}).get(profile) or {}
        if over.get('all'):
            self.skills = {k: True for k in self.skills}
            self.features = {k: True for k in self.features}
            self.sensors = {k: True for k in self.sensors}
        if 'manip_task' in over:
            self.manip_task = bool(over['manip_task'])
        self.profile = profile

    def skill_ok(self, skill: str) -> bool:
        if not skill:
            return True
        if not self.skills.get(skill):
            return False
        return self.manip_task or skill in self.legacy_skills

    def feature_ok(self, name: str) -> bool:
        return not name or bool(self.features.get(name))

    def sensor_ok(self, name: str) -> bool:
        return bool(self.sensors.get(name)) or name in self.live_sensors

    def check_item_supply(self, item_cfg: dict, *, item_id=None):
        """공급 요청 → 거절 이유 · 지원하면 None."""
        skill = item_cfg.get('supply_skill')
        if skill == 'coop_transport':
            return None if self.feature_ok('cooperative_transport') else 'UNSUPPORTED: 협동 운반 실행부 미준비'
        if not self.skill_ok(skill):
            return f'UNSUPPORTED: {skill} 실행부 미준비 (capabilities.yaml)'
        if skill == 'stock_pick' and not self.profile.startswith('fake') and item_id not in self.stock_pick_items:
            return 'UNSUPPORTED: 재고 박스 품목별 공급 경로 미보정'
        return None

    def check_feature(self, name: str):
        return None if self.feature_ok(name) else f'UNSUPPORTED: {name} 실행부 미준비 (capabilities.yaml)'

    def to_msgs(self, *, toolbox_cleanup=False):
        from repair_interfaces.msg import Capability
        out = [Capability(name='manip_task', enabled=self.manip_task, reason='')]
        out += [Capability(name=f'skill.{k}', enabled=self.skill_ok(k), reason='') for k in self.skills]
        out += [Capability(name=f'feature.{k}', enabled=self.feature_ok(k) or (k == 'cleanup' and toolbox_cleanup),
                           reason='등록된 Pocket 공구상자 회수' if k == 'cleanup' and toolbox_cleanup else '')
                for k in self.features]
        for k in self.sensors:
            on = self.sensor_ok(k)
            out.append(Capability(name=f'sensor.{k}', enabled=on, reason='토픽 수신' if k in self.live_sensors else ''))
        return out
