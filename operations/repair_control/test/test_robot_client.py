"""RobotHandle (주행 · 팔 액션 클라이언트) — 가동 확인 · 수락 전 취소 · 늦은 수락 · 쉬는 로봇 취소 (PR #17 리뷰 3차)."""
import threading
import time
import types

import pytest
from fakes import _Log

from repair_common.config_loader import load_locations, load_robots


class Fut:
    def __init__(self, value=None, delay=0.0):
        self.value, self.at, self.cbs = value, time.monotonic() + delay, []

    def done(self):
        return time.monotonic() >= self.at

    def result(self):
        return self.value

    def add_done_callback(self, cb):
        self.cbs.append(cb)


class GH:
    accepted = True

    def __init__(self):
        self.cancelled = False

    def cancel_goal_async(self):
        self.cancelled = True

    def get_result_async(self):
        return Fut(types.SimpleNamespace(result=types.SimpleNamespace(success=not self.cancelled)), 0.05)


class AC:
    """ActionClient 흉내. accept_delay 로 수락을 늦춘다."""
    def __init__(self, node, typ, name, callback_group=None):
        self.name, self.ready, self.accept_delay, self.gh = name, True, 0.0, GH()

    def server_is_ready(self):
        return self.ready

    def wait_for_server(self, timeout_sec=0):
        return self.ready

    def send_goal_async(self, goal):
        self.gh = GH()
        self.fut = Fut(self.gh, self.accept_delay)
        return self.fut


@pytest.fixture
def robot(monkeypatch):
    from repair_control import clients
    monkeypatch.setattr(clients, 'ActionClient', AC)
    monkeypatch.setattr(clients, 'MoveTo', types.SimpleNamespace(Goal=lambda: types.SimpleNamespace()))
    node = types.SimpleNamespace(events=_Log())
    return clients.RobotHandle(node, 'robot1', load_robots()['robots']['robot1'], load_locations(), None)


def test_offline_robot_is_not_available(robot):
    assert robot.available()
    robot._pp.ready = False                              # 팔 서버 없음 (PC A 에서 안 띄움)
    assert not robot.online() and not robot.available()


def test_cancel_before_accept_is_delivered(robot):
    robot._move.accept_delay = 0.3
    out = {}
    th = threading.Thread(target=lambda: out.update(ok=robot.move_to('stock')))
    th.start()
    time.sleep(0.05)
    robot.cancel()                                       # 수락 전 취소
    th.join(3)
    assert robot._move.gh.cancelled and out['ok'] is False


def test_cancel_while_idle_does_not_kill_next_move(robot):
    robot.cancel()                                       # 쉬는 중 취소 · 비상정지
    robot.set_estop(True)
    robot.set_estop(False)
    assert robot.move_to('stock') is True                # 다음 이동은 정상


def test_late_accept_is_cancelled(robot):
    robot._move.accept_delay = 10.0
    ok = robot._run(robot._move, 'move_to', object(), 1.0, accept_timeout=0.1)
    assert ok is False and robot._move.fut.cbs           # 포기하면서 늦은 수락 취소 콜백 등록
    robot._move.fut.cbs[0](robot._move.fut)
    assert robot._move.gh.cancelled


def test_cancel_or_estop_just_before_send_is_not_lost(robot):
    """리뷰 4차에서 같이 찾은 틈: 작업 취소 · 비상정지가 단계 시작 직전에 들어오면 cancel() 은 무시하므로 _run 이 직접 확인."""
    sent = []
    orig = robot._move.send_goal_async
    robot._move.send_goal_async = lambda g: (sent.append(g), orig(g))[1]
    robot.guard = lambda: True                           # 작업 취소됨
    assert robot.move_to('stock') is False and sent == []
    robot.guard = None
    robot.node.estop = True                              # 비상정지
    assert robot.move_to('stock') is False and sent == []
    robot.node.estop = False
    assert robot.move_to('stock') is True and len(sent) == 1


def test_arm_not_confirmed_folded_blocks_driving(robot, monkeypatch):
    """리뷰 4차: 취소 뒤 팔 접기에 실패했는데 stopped 로 끝나 펴진 팔로 주행하던 문제."""
    from repair_control import clients
    monkeypatch.setattr(clients, 'PickPlace', types.SimpleNamespace(Goal=type('G', (), {'PICK': 0, 'PLACE': 1})))

    def result(msg):
        gh = GH()
        gh.get_result_async = lambda: Fut(types.SimpleNamespace(
            status=6, result=types.SimpleNamespace(success=False, message=msg)), 0.0)
        return gh
    robot._pp.send_goal_async = lambda g: Fut(result('stop_home_failed'), 0.0)
    assert robot.place('driver', 'tray') is False
    assert robot.arm_safe is False and robot.move_to('stock') is False      # 펴진 팔로 주행 금지
    robot.arm_safe = True                                                   # 작업자 확인(소환) 후
    robot._pp.send_goal_async = lambda g: Fut(result('stopped'), 0.0)
    assert robot.place('driver', 'tray') is False and robot.arm_safe is True   # 접힘까지 확인된 정지는 주행 가능


def test_offline_shows_in_status_but_keeps_internal_state(robot):
    from repair_interfaces.msg import RobotState
    robot._move.ready = False
    assert robot.to_msg().state == RobotState.OFFLINE
    assert robot.state == RobotState.CHARGING            # 다시 뜨면 원래 상태로
    robot._move.ready = True
    assert robot.to_msg().state == RobotState.CHARGING
    robot._move.ready = False
    robot.state = RobotState.ESTOP
    assert robot.to_msg().state == RobotState.ESTOP      # 비상정지 표시가 우선


@pytest.mark.parametrize('message, safe', [
    ('timeout_side_lift_clear', False), ('tray_settle_unverifiable', False),
    ('place_settle_unverifiable', False), ('timeout', False),
    ('grasp_lost', True), ('unknown_item', True), ('stopped', True)])
def test_arm_reason_classification(robot, monkeypatch, message, safe):
    def run(*_):
        robot.last_message = message
        return False
    monkeypatch.setattr(robot, '_run', run)
    robot.node.events.error = lambda *a, **k: None
    assert robot._arm(None, 1.0) is False and robot.arm_safe is safe


def test_detect_waits_longer_than_snapshot_timeout(monkeypatch):
    from repair_control import clients
    waited = []
    monkeypatch.setattr(clients, 'wait_future', lambda fut, timeout: waited.append(timeout))
    monkeypatch.setattr(clients, 'Detect', types.SimpleNamespace(Request=types.SimpleNamespace))
    d = object.__new__(clients.DetectClient)
    d.node = types.SimpleNamespace(robots={})
    d.cli = types.SimpleNamespace(wait_for_service=lambda timeout_sec: True, call_async=lambda req: None)
    assert d.detect('robot1', 'driver') is None and waited == [55.0]


@pytest.mark.parametrize('success', [True, False])
def test_detect_client_preserves_item_request_and_returns_only_success_pose(monkeypatch, success):
    from repair_control import clients

    sent = []
    pose = object()
    response = types.SimpleNamespace(success=success, pose=pose)
    monkeypatch.setattr(clients, 'Detect', types.SimpleNamespace(Request=types.SimpleNamespace))
    monkeypatch.setattr(clients, 'wait_future', lambda future, timeout: future)
    d = object.__new__(clients.DetectClient)
    d.node = types.SimpleNamespace(robots={})
    d.cli = types.SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda req: (sent.append(req), response)[1],
    )

    result = d.detect('robot2', 'toolbox_A')

    assert len(sent) == 1
    assert sent[0].robot_id == 'robot2' and sent[0].item == 'toolbox_A'
    assert result is (pose if success else None)
