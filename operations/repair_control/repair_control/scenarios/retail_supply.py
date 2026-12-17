"""Single-item retail supply using the fitted-top Detect and V2 PickPlace contracts."""

from repair_interfaces.msg import RobotState

from ..task_manager import Step

BOTTLES = ('engine_oil', 'washer_fluid', 'bulb_box')    # 판매대 PickPlace 대상


def uses_retail_pickplace(node, item):
    caps = getattr(node, 'capabilities', None)
    return bool(caps and not caps.profile.startswith('fake') and item in BOTTLES)


def request_error(node, items):
    if not any(uses_retail_pickplace(node, item) for item in items):
        return None
    if len(items) != 1:
        return '판매품 PickPlace 공급은 품목 1종씩 요청해야 합니다'
    if not node.capabilities.skill_ok('retail_pick') or not node.detector.retail_top.service_is_ready():
        return 'UNSUPPORTED: 판매품 윗면 관측 및 집기 접속 미준비'
    return None


def delivery_steps(node, task, item, robot):
    source = node.locs['items'][item]['pick_from']
    return [
        Step('move', source), Step('retail_pick', item, source),
        Step('move', node.tasks.tray(task)), Step('retail_place', item, task.workplace),
        Step('home', robot.home),
    ]


def record_placement(node, task, robot, item):
    robot.holding = ''
    node.sessions.handoff(task.workplace, task.id, [item], [robot.id])


def execute_step(runner, robot, step):
    node, task = runner.node, runner.task
    location = step.arg if step.kind == 'retail_pick' else node.tasks.tray(task)
    if (robot.location != location or node.reservations.snapshot().get(location) != robot.id
            or not node.ops.begin(robot, step.kind, location, task.id,
                                  extra_zones=('shelf_search',) if step.kind == 'retail_pick' else ())):
        robot.last_message = 'retail_supply_reservation_unavailable'
        return False
    try:
        if step.kind == 'retail_pick':
            robot.state = RobotState.DETECTING
            robot.arm_safe = False
            pose = node.detector.detect(robot.id, step.target, retail_top=True)
            if pose is None:
                robot.last_message = 'retail_top_observation_unconfirmed'
                return False
            robot.arm_safe = True
            runner._check()
            ok = robot.pick(step.target, pose, retail=True)
            if ok:
                robot.holding = step.target
            return ok
        ok = robot.place(step.target, f'retail_place:{step.arg}')
        if ok:
            record_placement(node, task, robot, step.target)
        return ok
    finally:
        node.ops.end(robot, robot.arm_safe, task.id, retain_zones_on_failure=True)
