"""관리자 GUI 의 순수 로직 (Qt · ROS 없이 시험 가능): 로그 필터 · 카메라 선택 · 운영 명령 · 기능 준비."""
from repair_common import names

LEVEL_RANK = {'info': 0, 'warn': 1, 'error': 2}
CAMERA_ROBOTS = ('robot1', 'robot2', 'robot3')         # 카메라 화면 대상 (관제가 robot.camera 로 알려 준다)
# (표시, command, items, 필요한 capability 이름 · 빈 문자열이면 항상)
OPS_BUTTONS = (
    ('대기', 'WAIT', (), ''), ('정리', 'CLEANUP', (), 'feature.cleanup'), ('복귀', 'RETURN_HOME', (), ''),
    ('범퍼 공급', 'REQUEST', ('front_bumper',), 'feature.cooperative_transport'),
    ('범퍼 폐기', 'CLEANUP', ('front_bumper',), 'feature.bumper_dispose'),
    ('워셔액 보충', 'ASSIST', ('WASHER_REFILL',), 'feature.assist'),
    ('엔진오일 보충', 'ASSIST', ('ENGINE_OIL_REFILL',), 'feature.assist'),
)


def camera_topic(robot_id: str, camera: str) -> str:
    """control 이 정한 camera(nav_cam | wrist_cam | '') → 구독할 토픽. 없으면 ''. 로봇 3대 밖은 구독 안 함."""
    if robot_id not in CAMERA_ROBOTS:
        return ''
    return {'nav_cam': names.ns(robot_id, names.NAV_CAM_RGB),
            'wrist_cam': names.ns(robot_id, names.ISAAC_WRIST_RGB)}.get(camera, '')


def filter_events(events, level='', robot='', category=''):
    """최신 → 오래된 순. level 은 그 수준 이상."""
    floor = LEVEL_RANK.get(level, 0) if level else 0
    return [e for e in reversed(list(events))
            if LEVEL_RANK.get(e.level, 0) >= floor
            and (not robot or e.robot_id == robot) and (not category or e.category == category)]


def caps_map(capabilities):
    return {c.name: c for c in capabilities}


def button_state(need: str, caps: dict):
    """(사용 가능, 사유). capabilities 에 없는 이름은 사용 가능으로 본다 (하드코딩 금지 · 관제가 최종 거절)."""
    c = caps.get(need) if need else None
    return (True, '') if c is None or c.enabled else (False, f'준비 안 됨 ({need})')
