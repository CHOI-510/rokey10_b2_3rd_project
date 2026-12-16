"""Bid for the first leg and hand the assigned robot to the shared FSM."""
import time


def run_bid(node, task, start, fail, loc=None):
    """L3-B: 로봇 미정 작업의 첫 구간(pick_from)을 RMF Dispatcher 입찰로 보낸다.
    underway 로 배정되면 그 이동을 넘겨받고(adopt) start([로봇]). 입찰 실패 · 시간 초과 · 바쁜 로봇이면
    booking 취소 · 정지 확인 뒤 own 규칙으로 배정. 아무도 없으면 fail(이유) · 재고 되돌림."""
    item = task.items[0] if task.items else None
    spec = node.locs['items'][item] if item else {}
    loc = loc or spec['pick_from']                                  # CLEANUP 은 호출자가 트레이를 넘긴다
    requires = getattr(task, 'bid_requires', '') or spec.get('requires')

    def check():
        if task.cancel_event.is_set():
            raise RuntimeError('작업 취소')

    got = node.mover.dispatch(task, loc, check)
    if got:
        robot, booking = got
        task.robot_ids.append(robot.id)
        try:
            node.mover.adopt(robot, loc, booking, check)   # 실패해도 FSM 이 첫 이동부터 다시 판단한다
        except Exception as error:                          # 작업 취소 → FSM 이 복귀 · 재고를 처리한다
            node.events.warn(f'RMF 입찰 이동 중단: {error}', robot_id=robot.id, task_id=task.id)
        return start([robot])
    while not task.cancel_event.is_set():
        with node.lock:
            robots = node.allocator.pick(node.robots, 1, requirements=[requires])
            if robots:
                robots[0].task_id = task.id
                task.robot_ids.append(robots[0].id)
                node.events.info(f'{task.id}: RMF 입찰 대신 own 배정 → {robots[0].id}', task_id=task.id)
                return start(robots)
        if got is False:                                    # 조건에 맞는 유휴 로봇 없음 → own 과 같이 거절
            if item:
                node.inventory.put(item)
            return fail(f'배정 가능한 로봇 없음: {item}')
        time.sleep(0.5)
    if item:
        node.inventory.put(item)
    fail('RMF 입찰 · own 배정 전 취소')
