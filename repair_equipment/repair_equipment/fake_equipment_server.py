"""장비 fake 액션 서버 · 실제 장비(Isaac)를 움직이지 않는다.

namespace = equipment.yaml 의 키 (/lift_1 · /lift_2 · /car_1 · /car_2).
operation 과 target 을 equipment.yaml 의 ops 로 검사하고, duration_sec 동안 phase 피드백 후 성공.
실패 테스트: ros2 param set /lift_1/fake_equipment_server fail true
"""
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from repair_interfaces.action import EquipmentTask
from repair_common import names
from repair_common.config_loader import load_equipment


class FakeEquipment(Node):
    def __init__(self):
        super().__init__('fake_equipment_server')
        self.kind = self.get_namespace().strip('/')
        cfg = (load_equipment().get('equipment') or {}).get(self.kind)
        if cfg is None:
            raise ValueError(f'equipment.yaml 에 없는 장비 namespace: {self.kind}')
        self.ops = {op: list(t or []) for op, t in (cfg.get('ops') or {}).items()}
        self.declare_parameter('duration_sec', 2.0)
        self.declare_parameter('fail', False)
        self._lock = threading.Lock()
        self._busy = False
        self._server = ActionServer(
            self, EquipmentTask, names.EQUIPMENT_TASK,
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def _goal(self, request):
        with self._lock:
            targets = self.ops.get(request.operation)
            if self._busy or targets is None or (targets and request.target not in targets):
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def _execute(self, goal):
        result = EquipmentTask.Result()
        try:
            deadline = time.monotonic() + max(0.0, float(self.get_parameter('duration_sec').value))
            while time.monotonic() < deadline:
                if goal.is_cancel_requested:
                    result.message = 'FAKE_CANCELED'
                    goal.canceled()
                    return result
                feedback = EquipmentTask.Feedback()
                feedback.phase = f'FAKE {request_text(goal)}'
                goal.publish_feedback(feedback)
                time.sleep(0.1)
            if goal.is_cancel_requested:
                result.message = 'FAKE_CANCELED'
                goal.canceled()
                return result
            result.success = not bool(self.get_parameter('fail').value)
            result.message = 'FAKE_ONLY: no physical movement' if result.success else 'FAKE_FAIL'
            if result.success:
                goal.succeed()
            else:
                goal.abort()
            return result
        finally:
            with self._lock:
                self._busy = False


def request_text(goal):
    return f'{goal.request.operation} {goal.request.target}'.strip()


def main():
    rclpy.init()
    node = FakeEquipment()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
