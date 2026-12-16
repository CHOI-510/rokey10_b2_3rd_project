"""작업자 승인 기반 단일 로봇 복구 · 이동은 기존 관제 소환 계약으로 위임."""
from repair_interfaces.msg import RobotState


def recover_robot(node, robot_id: str, location: str, physical_safe: bool):
    """복구 시작만 접수한다. FAILED 외 상태·격리·비상정지는 절대 해제하지 않는다."""
    robot = node.robots.get(robot_id)
    if robot is None:
        return False, f'가동 중인 로봇이 아님: {robot_id}'
    if not physical_safe:
        return False, '베이스 정지 · 팔 안전 자세 · 적재물/보닛 상태를 확인해야 합니다'
    if location not in node.locs['locations']:
        return False, f'없는 장소: {location}'
    if getattr(node, 'real_mode', False) and location in getattr(node, 'provisional', set()):
        return False, f'임시(provisional) 좌표는 real_mode 에서 이동 불가: {location}'
    mover = getattr(node, 'mover', None)
    if hasattr(mover, 'can_go') and not mover.can_go(location):
        return False, 'RMF graph에서 승인되지 않은 목적지'
    with node.lock:
        if robot.state != RobotState.FAILED:
            return False, f'{robot.id} 복구 대상 아님: {robot.state} (FAILED만 허용)'
        if robot.task_id or robot.in_step:
            return False, f'{robot.id} 작업 정리 미완료 · 작업을 먼저 확인하세요'
        if robot.control_override or robot.holding:
            return False, f'{robot.id} 제어권/보유물 격리 상태 · 운영 RELEASE 절차가 필요합니다'
        if node.estop:
            return False, '비상정지 중 · 안전 담당자가 비상정지를 해제한 뒤 요청하세요'
        if not robot.online():
            return False, f'{robot.id} 주행 · 팔 서버 없음'
        # arm_safe 해제는 기존 summon()이 모든 이동 가드 통과 후에만 수행한다.
    accepted, message = node.summon(robot.id, location)
    if accepted:
        node.events.warn(f'작업자 확인 Recovery 요청 · {location} 이동 시작', robot_id=robot.id,
                         category='recovery')
    return accepted, message
